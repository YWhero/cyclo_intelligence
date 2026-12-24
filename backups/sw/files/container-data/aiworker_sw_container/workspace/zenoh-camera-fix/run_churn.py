import subprocess, os, sys, time, pathlib, json, signal
label=sys.argv[1]; duration=int(sys.argv[2]); root=pathlib.Path(__file__).parent
out=root/label;out.mkdir(exist_ok=True)
env=os.environ.copy()
if len(sys.argv)>3:env['LD_LIBRARY_PATH']=sys.argv[3]+':'+env.get('LD_LIBRARY_PATH','')
processes=[]; files=[]
def start(role,index):
 f=(out/f'{role}-{index}.log').open('w');files.append(f)
 p=subprocess.Popen([str(root/'churn'),role],stdout=f,stderr=subprocess.STDOUT,env=env);processes.append((role,index,p));return p
try:
 start('router',0);time.sleep(1);start('pub',0)
 for i in range(4):start('churn',i)
 begin=time.monotonic();last=begin;paused=False;resumed=False
 while time.monotonic()-begin<duration:
  time.sleep(1)
  if os.environ.get('TEST_CLIENT') and not paused and time.monotonic()-begin>=30:
   processes[0][2].send_signal(signal.SIGSTOP);paused=True;print('isolated router paused',flush=True)
  if paused and not resumed and time.monotonic()-begin>=35:
   processes[0][2].send_signal(signal.SIGCONT);resumed=True;print('isolated router resumed',flush=True)
  if time.monotonic()-last>=20:
   print(label,round(time.monotonic()-begin),'seconds',[(r,i,p.poll()) for r,i,p in processes],flush=True);last=time.monotonic()
 report={}
 for role,i,p in processes:
  path=out/f'{role}-{i}.log';lines=path.read_text().splitlines()
  report[f'{role}-{i}']={'pid':p.pid,'exit':p.poll(),'last':lines[-3:],'log_age':round(time.time()-path.stat().st_mtime,1)}
  if role=='pub' and time.time()-path.stat().st_mtime>10:
   with (out/'stalled-stack.txt').open('w') as f:
    subprocess.run(['gdb','-batch','-ex','set pagination off','-ex','thread apply all bt 25','-p',str(p.pid)],stdout=f,stderr=subprocess.STDOUT,timeout=20)
 (out/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
finally:
 for _,_,p in reversed(processes):p.kill() if p.poll() is None else None
 for _,_,p in processes:p.wait()
 for f in files:f.close()
