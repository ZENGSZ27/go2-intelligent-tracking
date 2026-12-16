"""Pure hardware command gate. No SDK imports or motion on import."""
import math

def command_gate(now, request, sensors):
    if not request.get('armed'): return (0.,0.,'disarmed')
    for key,limit in [('heartbeat',.30),('vision_time',.25)]:
        age=now-request.get(key,-math.inf)
        if not 0 <= age <= limit: return (0.,0.,'stale_'+key)
    for key,limit in [('sport_time',.40),('cloud_time',.40),('low_time',.40)]:
        age=now-sensors.get(key,-math.inf)
        if not 0 <= age <= limit:return (0.,0.,'stale_'+key)
    if not sensors.get('state_ok'):return (0.,0.,'state_changed_or_invalid')
    if not sensors.get('clearance',-1.)>.65:return (0.,0.,'obstacle_or_invalid_cloud')
    d=request.get('distance',0.);b=request.get('bearing',math.nan)
    if not math.isfinite(d) or not math.isfinite(b) or not .95<d<6.:return (0.,0.,'target_distance_invalid')
    v=request.get('vx',0.);w=request.get('wz',0.)
    if not math.isfinite(v+w):return (0.,0.,'nonfinite_command')
    return (max(0.,min(.10,v)),max(-.20,min(.20,w)),'follow')
