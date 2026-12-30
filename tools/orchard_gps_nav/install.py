from pathlib import Path
import ast,subprocess,sys
def once(s,a,b):
    if s.count(a)!=1:raise ValueError('지원하지 않는 launch 구성: '+a)
    return s.replace(a,b)
def generate(s,folder):
    s=once(s,"odom_frame_id='odom',publish_tf=True","odom_frame_id='odom',publish_tf=False")
    # Replace the two exact top-level launch actions. Do not change the optional RGB-D producer.
    lines=s.splitlines(True); changes=[]
    for exe in ('odom_relay','rtabmap'):
        matches=[]
        for n in ast.walk(ast.parse(s)):
            if not isinstance(n,ast.Expr) or not isinstance(n.value,ast.Call):continue
            q=n.value
            if ast.unparse(q.func)!='actions.append' or len(q.args)!=1:continue
            z=q.args[0]
            if isinstance(z,ast.Call) and ast.unparse(z.func)=='Node' and any(k.arg=='executable' and isinstance(k.value,ast.Constant) and k.value.value==exe for k in z.keywords): matches.append(n)
        if len(matches)!=1:raise ValueError('expected exactly one launch action for '+exe)
        n=matches[0];pad=' '*n.col_offset
        add=(pad+'from launch.actions import ExecuteProcess\n'+pad+'actions.append(ExecuteProcess(cmd='+repr(['/usr/bin/python3',str(folder/'runtime.py'),'--ros-args','-r','__node:=orchard_gps_localizer'])+",output='screen'))\n") if exe=='odom_relay' else ''
        changes.append((n.lineno-1,n.end_lineno,add))
    for i,j,new in sorted(changes,reverse=True):lines[i:j]=[new]
    s=''.join(lines)
    for pat in ("update(odom_topic='/odom',robot_base_frame=", "['ros__parameters']['odom_topic']='/odom'", "update(odom_topic='/odom',max_velocity=", "odometry_topic='/odom',require_map_tf=True"):
        s=once(s,pat,pat.replace("'/odom'","'/orchard/gps_odom'"))
    s=once(s,"bridge.update(serial_port=", "bridge.update(max_speed_mps=0.05,serial_port=")
    s=once(s,"float(robot['max_speed_mps'])\n        radius=", "0.05\n        radius=")
    s=once(s,";speed=float(robot['max_speed_mps'])",";speed=0.05")
    compile(s,'gps.launch.py','exec');return s
if __name__=='__main__':
    tool=Path.home()/'ros2_ws/tools'; base=tool/'indoor_mapping/rtabmap_indoor/indoor.launch.py';folder=Path(__file__).resolve().parent
    dest=base.with_name('outdoor_gps_primary.launch.py');s=generate(base.read_text(),folder)
    if dest.exists() and dest.read_text()!=s:raise SystemExit('다른 GPS launch 파일이 있어 설치 중단: '+str(dest))
    if not dest.exists():dest.write_text(s)
    print('별도 GPS 주행 launch 준비 완료:',dest)
