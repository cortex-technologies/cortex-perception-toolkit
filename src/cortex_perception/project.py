"""Non-destructive, portable project settings; recordings remain external."""
from dataclasses import dataclass, asdict, field
import json
import os
from pathlib import Path
import tempfile

@dataclass
class Project:
    name: str
    bags: list[str] = field(default_factory=list)
    image_topic: str = ''
    cloud_topic: str = ''
    cursor_ns: int | None = None
    version: int = 1


def save_project(path, project):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.cortex-',suffix='.tmp',dir=path.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf8') as f:
            json.dump(asdict(project),f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def load_project(path):
    with open(path,encoding='utf8') as f:data=json.load(f)
    if data.get('version')!=1:raise ValueError('Unsupported project file version')
    if not isinstance(data.get('bags'),list) or not all(isinstance(x,str) for x in data['bags']):raise ValueError('Invalid bag list')
    return Project(**data)
