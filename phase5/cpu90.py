"""Read-only cgroup v2 /proc sampler. No ROS connection."""
import json,os,subprocess,sys,time
from pathlib import Path

def groups():
    names=subprocess.check_output(['docker','ps','--format','{{.Names}}'],text=True).split()
    names=[n for n in names if n.startswith('faster_tracker_') or n=='vins_pi']
    result={}
    if names:
        for line in subprocess.check_output(['docker','inspect','-f','{{.Name}} {{.State.Pid}}',*names],text=True).splitlines():
            n,pid=line.split()
            try:
                rel=Path('/proc',pid,'cgroup').read_text().split('0::/',1)[1].strip()
                result[n.strip('/')]=Path('/sys/fs/cgroup',rel)
            except (OSError,IndexError): pass
    return result

def run(d):
    try: paths=groups()
    except (OSError,subprocess.SubprocessError): paths={}
    start=time.monotonic()
    with (d/'diag/load.jsonl').open('w',buffering=1) as f:
        while time.monotonic()-start<110 and not (d/'.done').exists():
            row=dict(at=time.time(),elapsed=time.monotonic()-start,load=os.getloadavg(),containers={})
            for name in ('stat','pressure/cpu','pressure/io'):
                try: row[name]=(Path('/proc')/name).read_text().splitlines()[0]
                except (OSError,IndexError): pass
            for n,path in paths.items():
                try:
                    fields=dict(s.split() for s in (path/'cpu.stat').read_text().splitlines())
                    row['containers'][n]=[int(fields['usage_usec']),int(fields.get('nr_throttled',0))]
                    if n=='faster_tracker_4b_plan':
                        pids=[]
                        for pid in (path/'cgroup.procs').read_text().split():
                            try:
                                cmd=Path('/proc',pid,'cmdline').read_bytes().split(b'\0')
                                if b'/ws/planner_shadow.launch' in cmd and any(x.endswith(b'roslaunch') for x in cmd): pids.append(int(pid))
                            except OSError: pass
                        row['launch_pids']=pids
                except (OSError,ValueError,KeyError): pass
            print(json.dumps(row),file=f)
            time.sleep(.5)
if __name__=='__main__':run(Path(sys.argv[1]))
