"""Load just the revised stack evaluator in an opt-in simulation process."""
from pathlib import Path
import hashlib,sys,json,importlib.util
ORIGINAL='bc8777631d628eb82a9326216e45726933116082ebee4596d48ec2ca02aa1ef5'
CORRECTED='9313cabf10f3eff1a17c03d7868762a446d3db60b4ebb57ca344f6af8cef446f'
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def load():
    from robot_tasks.tasks.bench import stacked_books
    path=Path(__file__).resolve().with_name('stacked_books.py')
    if digest(stacked_books.__file__)!=ORIGINAL or digest(path)!=CORRECTED:raise RuntimeError('L3-03 source mismatch')
    spec=importlib.util.spec_from_file_location(stacked_books.__package__+'.support_v1',path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod
def install():
    from robot_tasks.tasks.bench import stacked_books
    mod=load()
    stacked_books.score=mod.score
    return mod
