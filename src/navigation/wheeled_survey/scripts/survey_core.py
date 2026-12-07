"""Survey geometry, terrain evidence and goal selection; no ROS or hardware I/O."""
import math
import numpy as np
from scipy import ndimage
from wheeled_nav.terrain_evidence import Terrain


def validate_config(config, require_start=True):
    a, s, t = (config[k] for k in ('arena', 'survey', 'terrain'))
    bounds = a['bounds']
    if (len(bounds) != 4 or not np.isfinite(bounds).all() or
            bounds[2] <= bounds[0] or bounds[3] <= bounds[1]):
        raise ValueError('arena.bounds must be [xmin,ymin,xmax,ymax]')
    for group in (s, t):
        for key, value in group.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError('invalid positive parameter: ' + key)
    if s['target_coverage'] > 1 or t['ground_confirmations'] != int(t['ground_confirmations']):
        raise ValueError('invalid coverage target or ground confirmation count')
    if min(bounds[2]-bounds[0], bounds[3]-bounds[1]) <= 2*s['boundary_inset']:
        raise ValueError('arena too small for boundary inset')
    if t['ground_band'] >= min(t['step_height'], t['drop_height']):
        raise ValueError('ground_band must be smaller than hazard thresholds')
    if np.prod(np.ceil((np.array(bounds[2:])-bounds[:2])/t['resolution'])) > 2000000:
        raise ValueError('terrain exceeds 2 million cell budget')
    region = config.get('assignment', {}).get('bounds')
    if region is not None:
        if (len(region)!=4 or not np.isfinite(region).all() or region[0]<bounds[0] or region[1]<bounds[1] or
                region[2]>bounds[2] or region[3]>bounds[3] or
                min(region[2]-region[0],region[3]-region[1])<=2*s['boundary_inset']):
            raise ValueError('assignment.bounds must be a nonempty rectangle inside arena')
    start, pad = a.get('start_body_xyyaw'), a.get('start_support_radius')
    if require_start or start is not None:
        if start is None or len(start) != 3 or not np.isfinite(start).all():
            raise ValueError('fill arena.start_body_xyyaw with the measured start pose')
        if not (bounds[0] < start[0] < bounds[2] and bounds[1] < start[1] < bounds[3]):
            raise ValueError('start must be inside arena')
    if require_start or pad is not None:
        if not isinstance(pad, (int, float)) or isinstance(pad, bool) or not math.isfinite(pad) or not t['support_radius']+t['resolution'] <= pad <= 1.5:
            raise ValueError('fill start_support_radius with the measured clear parking patch (<=1.5 m)')
        if start is not None and min(start[0]-bounds[0], start[1]-bounds[1], bounds[2]-start[0], bounds[3]-start[1]) < pad:
            raise ValueError('start support patch must fit inside arena')
    return config


def rectangle_spiral(bounds, inset, spacing, sample):
    """Closed rectangular rings connected inward, including the final strip."""
    x0, y0, x1, y1 = bounds
    vertices = []
    while x1-x0 > 2*inset and y1-y0 > 2*inset:
        l, b, r, top = x0+inset, y0+inset, x1-inset, y1-inset
        vertices.extend([(l,b), (r,b), (r,top), (l,top), (l,b)])
        x0, y0, x1, y1 = l, b, r, top
        inset = spacing
    # The remaining centre strip can be narrower than one full ring.
    if x1-x0 >= y1-y0:
        vertices.extend([(x0, (y0+y1)/2), (x1, (y0+y1)/2)])
    else:
        vertices.extend([((x0+x1)/2, y0), ((x0+x1)/2, y1)])
    points = [vertices[0]]
    for end in vertices[1:]:
        begin = points[-1]
        steps = max(1, int(math.ceil(math.dist(begin, end)/sample)))
        for i in range(1, steps+1):
            points.append(tuple(begin[j]+(end[j]-begin[j])*i/steps for j in (0,1)))
    return np.asarray(points)




class Survey:
    """Keep each selected goal until reached/blocked; repair missed coverage later."""
    def __init__(self, config):
        self.c = config['survey']
        self.bounds=config.get('assignment',{}).get('bounds') or config['arena']['bounds']
        self.route = rectangle_spiral(self.bounds, self.c['boundary_inset'],
                                      self.c['lane_spacing'], self.c['waypoint_spacing'])
        self.index = 0
        self.goal = None
        self.goal_started = 0.0
        self.failed = {}
        self.state = 'WAIT_GROUND'
        self.unvisited_guides = []
        self.blocked_since = None

    def select(self, terrain, body, now, planner_state=''):
        if terrain.coverage_fraction() >= self.c['target_coverage']:
            self.goal = None
            self.state = 'COVERAGE_REACHED'
            return None
        if self.goal is not None:
            if np.linalg.norm(np.asarray(self.goal)-body[:2]) < self.c['goal_tolerance']:
                self.goal = None
                self.blocked_since = None
            else:
                blocked = any(s in planner_state for s in ('NO_PATH', 'OCCUPIED', 'NO_VALID', 'OUTSIDE_SUPPORT'))
                self.blocked_since = (self.blocked_since if self.blocked_since is not None else now) if blocked else None
                if (now-self.goal_started < self.c['goal_timeout'] and
                        (self.blocked_since is None or now-self.blocked_since < self.c['blocked_timeout'])):
                    self.state = 'FOLLOWING'
                    return self.goal
                self.failed[tuple(self.goal)] = now+self.c['retry_cooldown']
                self.goal = None
        free = terrain.support()
        ix,iy = terrain.indices(body[:2])
        if not (0<=ix<terrain.width and 0<=iy<terrain.height and free[iy,ix]):
            self.state = 'WAIT_GROUND_SUPPORT'
            return None
        labels,_ = ndimage.label(free)  # 4-connected: no diagonal hole crossing.
        reachable = labels == labels[iy,ix]
        while self.index < len(self.route) and np.linalg.norm(self.route[self.index]-body[:2]) < self.c['goal_tolerance']:
            self.index += 1
        if self.index < len(self.route):
            guide = self.route[self.index]
            gx,gy = terrain.indices(guide)
            if 0<=gx<terrain.width and 0<=gy<terrain.height and terrain.state[gy,gx] > Terrain.GROUND:
                self.unvisited_guides.append(self.index)
                self.index += 1
                guide = self.route[min(self.index,len(self.route)-1)]
        else:
            guide = np.asarray(body[:2])
        ys,xs = np.nonzero(reachable)
        xy = np.column_stack((terrain.x[ys,xs], terrain.y[ys,xs]))
        distance = np.linalg.norm(xy-body[:2],axis=1)
        # Prefer forward progress on the ring; if unavailable, approach a
        # frontier in observed ground. No goal is placed across an unseen hole.
        toward = np.linalg.norm(xy-guide,axis=1)
        unknown = ~terrain.seen
        gain = ndimage.uniform_filter(unknown.astype(float), size=max(3,int(2*self.c['lane_spacing']/terrain.r)))
        frontier = gain[ys,xs] > .05
        useful = ((toward < np.linalg.norm(guide-body[:2])-.25) if self.index<len(self.route) else frontier)
        minimum_step=self.c['goal_tolerance']+.10
        allowed = (distance>minimum_step) & (distance<=self.c['frontier_step'])
        inside=(xy[:,0]>=self.bounds[0])&(xy[:,1]>=self.bounds[1])&(xy[:,0]<self.bounds[2])&(xy[:,1]<self.bounds[3])
        eligible=inside.copy()
        for key,until in list(self.failed.items()):
            if now>=until:
                del self.failed[key]
            else:
                eligible &= np.linalg.norm(xy-key,axis=1) > .6
        allowed &= eligible
        choices = np.nonzero(allowed & useful)[0]
        if not len(choices):
            choices = np.nonzero(allowed & frontier)[0]
        if not len(choices):
            # Larger detours may need to cross already observed ground first.
            choices = np.nonzero((distance>minimum_step) & frontier & eligible & (distance>self.c['frontier_step']))[0]
        if not len(choices):
            self.state = 'PARTIAL_NO_FRONTIER'
            return None
        score = toward + .15*distance - self.c['lane_spacing']*gain[ys,xs]
        best = choices[np.argmin(score[choices])]
        self.goal = tuple(float(v) for v in xy[best])
        self.goal_started = now
        self.blocked_since = None
        self.state = 'NEW_GOAL'
        return self.goal
