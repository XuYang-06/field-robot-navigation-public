"""Ground evidence shared by mapping and navigation; no hardware I/O."""
import heapq
import math
import numpy as np
from scipy import ndimage

# Reserved terrain intensity; -1 remains unknown, positive values are heights.
NEGATIVE_OBSTACLE = -2.0


def negative_terrain(z, valid, resolution, drop=.12, slope=.35, noise=.08):
    """Observed steps/slopes and enclosed depressions; unknown cells drain.

    Priority flooding gives the lowest observed spill rim, so an open ramp
    does not become a crater. Missing returns supply neither a rim nor ground.
    """
    valid = np.asarray(valid, dtype=bool) & np.isfinite(z)
    hazard = np.zeros(valid.shape, dtype=bool)
    if not valid.any():
        return hazard
    rows, cols = np.nonzero(valid)
    y0,y1,x0,x1 = rows.min(),rows.max()+1,cols.min(),cols.max()+1
    a = np.asarray(z[y0:y1,x0:x1], dtype=float)
    v = valid[y0:y1,x0:x1]
    h,w = a.shape
    result = hazard[y0:y1,x0:x1]
    # Compare over 20 cm as well as immediate neighbours to reject height noise.
    for stride in (1, max(2, int(math.ceil(.2/resolution)))):
        for dy,dx in ((0,stride),(stride,0),(stride,stride),(stride,-stride)):
            sy,sx = slice(0,h-dy),slice(max(0,-dx),min(w,w-dx))
            ty,tx = slice(dy,h),slice(max(0,dx),min(w,w+dx))
            if h<=dy or w<=abs(dx):
                continue
            threshold = drop if stride==1 else max(noise,slope*resolution*math.hypot(dx,dy))
            paired = v[sy,sx] & v[ty,tx]
            dz = np.zeros(paired.shape)
            dz[paired] = np.abs(a[sy,sx][paired]-a[ty,tx][paired])
            bad = paired & (dz>=threshold)
            result[sy,sx] |= bad; result[ty,tx] |= bad
    boundary = v & ~ndimage.binary_erosion(v, structure=np.ones((3,3)), border_value=0)
    visited = ~v | boundary
    queue = [(float(a[y,x]), int(y), int(x)) for y,x in zip(*np.nonzero(boundary))]
    heapq.heapify(queue)
    while queue:
        level,y,x = heapq.heappop(queue)
        for dy,dx in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
            yy,xx=y+dy,x+dx
            if 0<=yy<h and 0<=xx<w and not visited[yy,xx]:
                visited[yy,xx]=True
                floor=float(a[yy,xx])
                if level-floor>=drop:
                    result[yy,xx]=True
                heapq.heappush(queue,(max(level,floor),yy,xx))
    return hazard


class Terrain:
    UNKNOWN, GROUND, ROCK, DROP = -1, 0, 1, 2

    def __init__(self, config):
        self.config = config
        self.p = config['terrain']
        self.r = self.p['resolution']
        self.bounds = np.asarray(config['arena']['bounds'], dtype=float)
        self.origin = self.bounds[:2]
        self.width, self.height = np.ceil((self.bounds[2:]-self.origin)/self.r).astype(int)
        self.state = np.full((self.height, self.width), -1, dtype=np.int8)
        self.streak = np.zeros_like(self.state, dtype=np.uint16)
        self.z = np.zeros_like(self.state, dtype=np.float32)
        self.seen = np.zeros_like(self.state, dtype=bool)
        self.seed = np.zeros_like(self.state, dtype=bool)
        self.negative = np.zeros_like(self.state, dtype=bool)
        self.drop_streak = np.zeros_like(self.state, dtype=np.uint8)
        start, pad = config['arena'].get('start_body_xyyaw'), config['arena'].get('start_support_radius')
        yy, xx = np.indices(self.state.shape)
        self.x = self.origin[0]+(xx+.5)*self.r
        self.y = self.origin[1]+(yy+.5)*self.r
        if start is not None and pad is not None:
            self.seed = (self.x-start[0])**2+(self.y-start[1])**2 <= pad**2
        self.last_plane = None
        self.accepted_scans = 0

    def indices(self, xy):
        return np.floor((np.asarray(xy)-self.origin)/self.r).astype(int)

    def integrate(self, points, body, sensor_z, sensor_height):
        points = np.asarray(points, dtype=float).reshape((-1,3))
        keep = np.isfinite(points).all(axis=1)
        keep &= np.linalg.norm(points[:,:2]-body[:2], axis=1) <= self.p['max_range']
        keep &= (points[:,:2] >= self.origin).all(axis=1) & (points[:,:2] < self.bounds[2:]).all(axis=1)
        points = points[keep]
        if len(points) < 20:
            return False
        # Fit a local ground plane around the actual chassis, anchored by its
        # measured sensor height. Far rocks and pit bottoms cannot set the floor.
        xy = points[:,:2]-body[:2]
        expected = sensor_z-sensor_height
        near = (np.linalg.norm(xy, axis=1) < 2.5) & (np.abs(points[:,2]-expected) < .25)
        candidates = points[near]
        if len(candidates) < 20:
            return False
        design = np.column_stack((candidates[:,:2]-body[:2], np.ones(len(candidates))))
        valid = np.ones(len(candidates), dtype=bool)
        for _ in range(3):
            if np.count_nonzero(valid) < 20:
                return False
            plane, _, rank, _ = np.linalg.lstsq(design[valid], candidates[valid,2], rcond=None)
            if rank != 3:
                return False
            valid = np.abs(candidates[:,2]-design.dot(plane)) < self.p['ground_band']
        if (np.linalg.norm(plane[:2]) > self.p['max_slope'] or
                abs(plane[2]-expected) > self.p['ground_band']):
            return False
        self.last_plane = plane
        residual = points[:,2]-(xy.dot(plane[:2])+plane[2])
        keep = residual <= self.p['robot_height']
        points, residual = points[keep], residual[keep]
        ij = self.indices(points[:,:2])
        flat = ij[:,1]*self.width+ij[:,0]
        size = self.state.size
        low, high, zlow = np.full(size, np.inf), np.full(size, -np.inf), np.full(size, np.inf)
        np.minimum.at(low, flat, residual)
        np.maximum.at(high, flat, residual)
        np.minimum.at(zlow, flat, points[:,2])
        observed = np.isfinite(low)
        rock = observed & ((high >= self.p['step_height']) | (high-low > self.p['roughness']))
        drop = observed & (low <= -self.p['drop_height'])
        ground = observed & (np.abs(low) <= self.p['ground_band']) & (np.abs(high) <= self.p['ground_band']) & ~rock & ~drop
        state, streak = self.state.ravel(), self.streak.ravel()
        # Missing returns never erase obstacles. Clearing requires fresh ground
        # in this very cell on several scans, including after another robot moves.
        streak[observed & ~ground] = 0
        streak[ground] = np.minimum(streak[ground]+1, int(self.p['ground_confirmations']))
        state[ground & (streak >= self.p['ground_confirmations'])] = self.GROUND
        state[rock] = self.ROCK
        state[drop] = self.DROP
        self.z.ravel()[observed] = zlow[observed]
        self.seen.ravel()[observed] = True
        # A ground-plane refit must not turn a known pit bottom into support.
        # Restrict geometric work to the current view; confirmed cells persist.
        ij0 = np.maximum(0,self.indices(np.asarray(body[:2])-self.p['max_range']))
        ij1 = np.minimum([self.width,self.height],self.indices(np.asarray(body[:2])+self.p['max_range'])+1)
        region = np.s_[ij0[1]:ij1[1],ij0[0]:ij1[0]]
        geometric = negative_terrain(self.z[region], self.seen[region] & (self.state[region]!=self.ROCK),
                                     self.r, self.p['drop_height'], self.p['max_slope'], self.p['ground_band'])
        candidate = drop.reshape(self.state.shape).copy()
        candidate[region] |= geometric
        # Only a fresh measured cell advances confirmation, not cached geometry.
        fresh = observed.reshape(self.state.shape)
        self.drop_streak[fresh & ~candidate]=0
        hit=fresh & candidate
        self.drop_streak[hit]=np.minimum(self.drop_streak[hit]+1,2)
        self.negative |= self.drop_streak>=2
        self.state[self.negative]=self.DROP
        self.accepted_scans += 1
        return True

    def support(self):
        ground = (self.state == self.GROUND) | (self.seed & (self.state == self.UNKNOWN))
        # Keep the whole footprint away from unobserved ground and confirmed
        # drops; zero-padding also prevents paths from crossing the arena edge.
        distance = ndimage.distance_transform_edt(np.pad(ground, 1))[1:-1,1:-1]*self.r
        return distance > self.p['support_radius'] + self.r*math.sqrt(2)/2

    def cloud(self):
        support = self.support()
        hazard = self.state > self.GROUND
        y, x = np.nonzero(support | hazard)
        intensity = np.where(self.state[y,x]==self.DROP,NEGATIVE_OBSTACLE,hazard[y,x].astype(float))
        return np.column_stack((self.x[y,x], self.y[y,x], self.z[y,x], intensity)).astype(np.float32)

    def coverage(self):
        # Observed-area proxy only. A skipped goal or a synthetic start patch
        # does not count as a measured region or proof of 3-D reconstruction.
        c = self.config['survey']['coverage_resolution']
        w,h = np.ceil((self.bounds[2:]-self.origin)/c).astype(int)
        result = np.zeros((h,w), dtype=bool)
        ys,xs = np.nonzero(self.seen)
        ix = np.floor((self.x[ys,xs]-self.origin[0])/c).astype(int)
        iy = np.floor((self.y[ys,xs]-self.origin[1])/c).astype(int)
        result[iy,ix] = True
        return result

    def coverage_fraction(self):
        grid=self.coverage()
        region=self.config.get('assignment',{}).get('bounds')
        if region is None:
            return float(grid.mean())
        r=self.config['survey']['coverage_resolution']
        yy,xx=np.indices(grid.shape)
        x=self.origin[0]+(xx+.5)*r; y=self.origin[1]+(yy+.5)*r
        return float(grid[(x>=region[0])&(x<region[2])&(y>=region[1])&(y<region[3])].mean())

