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
    timeline_mode: str = 'sequence'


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
    data.setdefault('timeline_mode','record_time')
    if data['timeline_mode'] not in ('sequence','record_time'):raise ValueError('Unsupported timeline mode')
    return Project(**data)


def move_bag(project,source_index,destination_index):
    if not 0<=source_index<len(project.bags) or not 0<=destination_index<len(project.bags):raise IndexError('Recording position out of range')
    item=project.bags.pop(source_index);project.bags.insert(destination_index,item)


def create_project_scaffold(selected_path):
    """Create an isolated project directory; never overwrite an existing folder."""
    selected_path=Path(selected_path).expanduser()
    name=selected_path.name.removesuffix('.cortex.json')
    if not name or name in ('.','..'):raise ValueError('A project name is required')
    root=selected_path.parent/name
    root.mkdir(exist_ok=False)
    created=[]
    try:
        for directory in ('bags','camera_calibration','lidar_camera_calibration','images','pointclouds'):
            child=root/directory;child.mkdir();created.append(child)
        project_path=root/(name+'.cortex.json');save_project(project_path,Project(name))
        return project_path
    except Exception:
        for child in reversed(created):
            try:child.rmdir()
            except OSError:pass
        try:root.rmdir()
        except OSError:pass
        raise
