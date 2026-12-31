"""Two host shared queue. Jobs are claimed only after their exact policy is known."""
from ladder import *
from migrate import OLD,collect,reserved_old
from episode import get_expected
import fcntl,socket,shutil,traceback,collections
from contextlib import contextmanager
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
        with socket.create_connection(('127.0.0.1',17890),timeout=3) as s:
            s.sendall(b'CONNECT chatgpt.com:443 HTTP/1.1\r\nHost: chatgpt.com:443\r\n\r\n')
            return b' 200 ' in s.recv(128)
    except OSError:return False


U=D.parent/'simpleharness-ultra-20261229a'
S=D.parent/'simpleharness-static5x2-20261229a'
EX=D.parent/'simpleharness-eval10-20261229a'
@contextmanager
def mutex():
    with open(D/'pool.lock','a+') as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        try:yield
        finally:fcntl.flock(f,fcntl.LOCK_UN)
def stamp(i):return D/'claims'/(i+'.json')
def review(i):return D/'review'/(i+'.json')
def eligible(i):
    if stamp(i).exists() or review(i).exists():return False
    r=D/'retries'/(i+'.json')
    return not r.exists() or read(r)['after']<time.time()
def dispatch(i,k,jobs):
    if k is None:
        s=i[6:]
        a=dict(id=i,host=HOST,gpu=None,start=time.time(),stage=s,attempt=1+len(list((D/'tickets').glob(i+'-*.json'))))
        name=i+'-'+str(time.time_ns())
        args=['learn.py',str(HOST),s]
    else:
        assert not result_path(i).exists()
        n=1+len(list((D/'tickets').glob(i+'-n*.json')))
        a=ticket(case(i),k,n)
        name=i+f'-n{n}'
        get_expected(a)
        assert not native(a).exists()
        args=['episode.py',str(HOST),str(D/'tickets'/(name+'.json'))]
    a.update(log=name)
    with stamp(i).open('x') as f:json.dump(a,f)
    put(D/'tickets'/(name+'.json'),a)
    with (D/'logs'/(name+'.log')).open('xb') as f:
        p=subprocess.Popen([sys.executable,'-Bu',*args],cwd=D,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT)
    jobs[i]=(p,a)
    print(time.ctime(),'launch',i,k,p.pid)
def finish(i,p,a):
    logfile=D/'logs'/(a['log']+'.log')
    ok=False;retry=False
    if a['gpu'] is None:
        ok=bool(version(a['stage']))
    else:
        raw=native(a)/'result.json'
        data=read(raw) if raw.is_file() else {}
        if not result_path(i).exists() and data.get('evaluation_validity')=='valid':
            with logfile.open('ab') as f:
                subprocess.run([sys.executable,'-Bu','episode.py',str(HOST),str(D/'tickets'/(a['log']+'.json')),'--verify'],cwd=D,stdout=f,stderr=f)
        ok=result_path(i).is_file()
        err=str(data.get('error',''))
        trace=D/'runs'/a['run']/'turns.jsonl'
        empty=not (trace.exists() and trace.stat().st_size)
        lost=data.get('evaluation_validity')=='not_evaluated' and 'EOFError: Disconnected' in err
        retry=(lost or (empty and (not data or (data.get('evaluation_validity')=='not_evaluated' and not data.get('decisions'))))) and a['attempt']<3
    if not ok:
        log=logfile.read_text(errors='replace')[-4000:].lower()
        critical=any(key in log for key in ['account mismatch','tier mismatch','fast tier mismatch','fast requested','usage limit','quota exhausted','assertionerror'])
        if a['gpu'] is None and not critical and a['attempt']<3 and any(q in log for q in ('eoferror','timeouterror','disconnected','connect error','closed connection','broken pipe','jsondecodeerror','18 to 43 words','existing index only','bad evidence ids','new catalog function','recovery in this field','normal forward actions','physical relationship','the repair trigger','edit restricted')):retry=True
        if critical:put(D/'PAUSE',dict(incident=i,host=HOST,time=time.time()))
        if retry and not critical:put(D/'retries'/(i+'.json'),dict(after=time.time()+75*a['attempt'],attempt=a['attempt']))
        else:put(review(i),dict(a,rc=p.returncode))
    stamp(i).unlink()
    print(time.ctime(),'closed',i,p.returncode,ok)
    return ok
def view(a):
    z={n:a[n] for n in ('id','host','stage','gpu','attempt','start')}
    if 'run' in a:
        d=D/'runs'/a['run']
        z.update(run=a['run'],turns=len(list(d.glob('view-*.png'))))
        try:
            gate(d)
            z['confirmed']=(d/'fast-threads.jsonl').stat().st_size>0
        except (OSError,ValueError):pass
    return z
def guard():
    assert __debug__ and (D/'live').is_file()
    assert read(D/'live')['frozen']==sha((D/'frozen.sha256').read_bytes())
    verify()
    assert (OLD/"STOP").exists() and CFG["exact_generations"]==3 and not CFG["stop_early"]
    for h in (7803,17459):
        r=read(D/'checks'/f'ready-{h}.json')
        assert r['account']=='tuojing' and r['received']==SERVICE and r['host']==h
        assert read(D/'checks'/f'scenes-{h}.json')==SPEC['scenes']
    assert route()
    for s in SPEC['roots']:checked(version(s))
    print('verified',HOST,sorted(capacity()),SERVICE,flush=True)
def pending_priority(x):
    return (0 if x['phase'].startswith('dev') else 1 if x['phase']=='paired' else 3 if x['phase']=='final' else 2, x['seed'], x['task']!='L3-02',x['id'])
def busy_slots():
    busy=set()
    for f in (D/'claims').glob('*.json'):
        z=read(f)
        if z['host']==HOST and z['gpu'] is not None:busy.add(z['gpu'])
    return busy|reserved_old()
def list_ids(folder):
    return {p.stem for p in (D/folder).glob('*.json')}
def run():
    lock=open(D/f'queue-{HOST}.lock','a+')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    guard()
    jobs={};last=0;bad=0;err=0;paused=False;ok=False
    while True:
        try:
            for i,(p,a) in list(jobs.items()):
                if p.poll() is not None:
                    with mutex():valid=finish(i,p,a)
                    del jobs[i]
                    bad=0 if valid else bad+1
                    if bad>=3:put(D/f'PAUSE-{HOST}',dict(reason='three invalid receipts',time=time.time()))
            if time.time()-last>40:ok=route();last=time.time()
            now=time.time()
            free={k:v for k,v in capacity().items() if v<800}
            with mutex():
                paused=not (D/'live').is_file() or any((D/q).exists() for q in ('PAUSE','STOP',f'PAUSE-{HOST}',f'STOP-{HOST}')) or shutil.disk_usage(D).free<80*1024**3
                if list_ids('awaiting'):collect()
                states={t:advance(t) for t in TASKS}
                done=list_ids('results')
                claims=list_ids('claims')
                reviews=list_ids('review')
                pending=sorted((case(i)for i in list_ids('tasks')-done-claims-reviews-list_ids('awaiting') if eligible(i)),key=pending_priority)
                learning=sorted('learn-'+s for s in list_ids('plans')-list_ids('versions') if eligible('learn-'+s))
                if not paused and ok:
                    slots=sorted(set(free)-busy_slots())
                    for x,k in zip(pending,slots):
                        dispatch(x['id'],k,jobs)
                    room=max(0,3-sum(i.startswith('learn-')for i in claims))
                    for i in learning[:room]:dispatch(i,None,jobs)
                st=dict(host=HOST,time=now,pid=os.getpid(),paused=paused,route=ok,
                    active=[view(a)for _,a in jobs.values()],decisions=states,complete=len(done),new=len(done)-len(list_ids('audit')),inherited=len(list_ids('audit')),draining=sorted(list_ids('awaiting')),
                    registered=len(list_ids('tasks')),versions=sorted(list_ids('versions')),review=sorted(reviews))
                put(D/f'status-{HOST}.json',st)
                if not jobs and (all(v['state']=='complete'for v in states.values()) or (D/'STOP').exists()):
                    put(D/f'done-{HOST}.json',st);return
            err=0
        except Exception:
            traceback.print_exc();err+=1
            if err>=5:put(D/f'PAUSE-{HOST}',dict(reason='dispatch errors',time=time.time()))
        time.sleep(10 if not paused and ok and not err else 25)
if __name__=='__main__':
    if sys.argv[2]=='start':
        guard()
        with open(D/f'queue-{HOST}.log','ab') as log:
            p=subprocess.Popen([sys.executable,'-Bu','schedule.py',str(HOST),'run'],cwd=D,stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
        print('pid',p.pid);time.sleep(4);assert p.poll() is None
    elif sys.argv[2]=='run':run()
