"""One local worker per free 4090. Valid results, including failures, are final."""
from common import *
import fcntl,socket,traceback

def capacity():
    out=subprocess.check_output(['nvidia-smi','--query-gpu=index,name,memory.used','--format=csv,noheader,nounits'],text=True,timeout=12)
    slots={}
    for line in out.splitlines():
        i,name,v=map(str.strip,line.split(','))
        assert '4090' in name
        slots[int(i)]=int(v)
    assert set(slots)==set(range(SLOTS))
    return slots

def route():
    try:
        with socket.create_connection(('127.0.0.1',28332),timeout=3) as s:
            s.sendall(b'CONNECT chatgpt.com:443 HTTP/1.1\r\nHost: chatgpt.com:443\r\n\r\n')
            return b' 200 ' in s.recv(128)
    except OSError:return False

def setup():
    verify()
    assert read(D/'checks'/'prompts-17459.json')==read(D/'checks'/'prompts-7803.json')
    assert read(D/'checks'/'scenes-17459.json')==read(D/'checks'/'scenes-7803.json')
    ready=read(D/'checks'/f'ready-{HOST}.json')
    assert ready['account']=='tuojing' and ready['received']==SERVICE
    assert ready['host']==HOST and 0<=time.time()-ready['time']<3600
    assert not (D/'STOP').exists()
    assert route(), 'Waiting for Fast route'
    assert sha((D/'source.sha256').read_bytes())==read(D/'config.json')['frozen']
    assert len(read(D/'checks'/f'prompts-{HOST}.json'))==24
    print('ready',HOST,capacity(),flush=True)
    assert len([x for x in plan() if x['host']==HOST])==SLOTS*10
    from episode import get_expected
    for x in plan():
        if x['host']==HOST:
            tag=f"ah28-{x['id']}-n1"
            get_expected(dict(x,gpu=0,attempt=1,tag=tag,run=x['task']+'_'+tag))

def attempt(x,i):
    prev=list((D/'tickets').glob(x['id']+'-n*.json'))
    n=len(prev)+1
    tag=f"ah28-{x['id']}-n{n}"
    return dict(x,gpu=i,attempt=n,tag=tag,run=x['task']+'_'+tag,start=time.time())

def view(a):
    d=D/'runs'/a['run']
    result=dict(a)
    result['turns']=len(list(d.glob('view-*.png')))
    try:
        result['fast']=read(d/'service.json')==SERVICE
        result['verified']=json.loads((d/'account-check.jsonl').read_text().splitlines()[0])['verified']
        result['mode_ok']=read(d/'skill.json')['mode']==a['mode']
    except (OSError,ValueError,IndexError,KeyError):pass
    return result

def scheduler():
    lock=open(D/f'queue-{HOST}.lock','a+')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    setup()
    rows=[x for x in plan() if x['host']==HOST]
    if not (D/f'started-{HOST}').exists():
        put(D/f'started-{HOST}',dict(pid=os.getpid(),time=time.time(),rows=rows))
    active={}
    delay={}
    lastcheck=0
    ok=True
    while True:
        try:
            now=time.time()
            for i,(p,a) in list(active.items()):
                rc=p.poll()
                if rc is None:continue
                del active[i]
                print(time.ctime(),'return',a['run'],rc)
                if not (D/'results'/(a['id']+'.json')).exists():
                    path=CLIENT/'runs/eval'/a['run']/'result.json'
                    evaluated=False
                    if path.exists():
                        try:evaluated=read(path).get('evaluation_validity')=='valid'
                        except ValueError:evaluated=True
                    if evaluated or a['attempt']>=3:
                        put(D/'pending_review'/(a['id']+'.json'),dict(a,rc=rc))
                    else:delay[a['id']]=now+90*a['attempt']
            done=[x['id'] for x in rows if (D/'results'/(x['id']+'.json')).exists()]
            review=[x['id'] for x in rows if (D/'pending_review'/(x['id']+'.json')).exists() and x['id'] not in done]
            busy={a['id'] for p,a in active.values()}
            waiting=[x for x in rows if x['id'] not in set(done+review)|busy]
            paused=any((D/n).exists() for n in ['STOP','PAUSE',f'PAUSE-{HOST}'])
            mem=capacity()
            if __import__('shutil').disk_usage(D).free<70*1024**3:paused=True
            if waiting and len(active)<SLOTS and not paused and now-lastcheck>30:
                ok=route()
                lastcheck=now
            if not paused and ok:
                for i,v in sorted(mem.items()):
                    if i in active or v>800:continue
                    x=next((x for x in waiting if now>delay.get(x['id'],0)),None)
                    if not x:break
                    a=attempt(x,i)
                    ticket=D/'tickets'/f"{x['id']}-n{a['attempt']}.json"
                    put(ticket,a)
                    with open(D/'logs'/(a['run']+'.log'),'xb') as log:
                        p=subprocess.Popen([sys.executable,'-Bu','episode.py',str(HOST),str(ticket)],cwd=D,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
                    active[i]=(p,a)
                    waiting.remove(x)
                    print(time.ctime(),'dispatch',i,a['run'],p.pid)
                    time.sleep(.35)
            status=dict(host=HOST,time=time.time(),pid=os.getpid(),route=ok,paused=paused,total=len(rows),memory=mem,
                        active=[view(a) for p,a in active.values()],waiting=[x['id'] for x in waiting],done=done,review=review)
            put(D/f'status-{HOST}.json',status)
            if not waiting and not active:
                if not review:
                    put(D/f'done-{HOST}',status)
                    return
                time.sleep(25)
        except Exception:
            traceback.print_exc()
            time.sleep(12)
        time.sleep(6)
if __name__=='__main__':
    if sys.argv[2]=='start':
        setup()
        log=open(D/f'queue-{HOST}.log','ab')
        proc=subprocess.Popen([sys.executable,'-Bu','scheduler.py',str(HOST),'run'],cwd=D,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        print('queue pid',proc.pid)
        time.sleep(3)
        assert proc.poll() is None
    elif sys.argv[2]=='run':scheduler()
    else:setup()
