import sys,json,collections
g=collections.defaultdict(list)
for l in sys.stdin:
    d=json.loads(l); g[(d['noise'],d['lidar'])].append(d)
print("| noise | lidar | runs finished | raw odo pos RMSE (m) | fused pos RMSE (m) | raw yaw RMSE (rad) | fused yaw RMSE (rad) | fused max pos err (m) | mean NEES (ideal 3) | beams rejected |")
print("|---|---|---|---|---|---|---|---|---|---|")
for (n,l),v in g.items():
    m=lambda f:sum(x[f] for x in v)/len(v)
    rej=sum(x['lidarRejected'] for x in v)/max(1,sum(x['lidarUpdates']*12 for x in v))
    print("| %s | %s | %d/%d | %.3f | %.3f | %.3f | %.3f | %.3f | %.1f | %.1f%% |"%(n,"on" if l else "off",sum(x['finished'] for x in v),len(v),m('rmseRawPos'),m('rmseFusedPos'),m('rmseRawYaw'),m('rmseFusedYaw'),m('maxFusedPos'),m('meanNees'),100*rej))
print("obstacle-contact runs:",sum(x['truthInObstacle'] for v in g.values() for x in v),"of",sum(len(v) for v in g.values()))
