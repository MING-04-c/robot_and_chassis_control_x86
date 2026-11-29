"""Persistent per-gearbox inspection records. No automatic deletion."""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
from datetime import datetime
from statistics import fmean
from uuid import uuid4
import zipfile


def stamp():
    return datetime.now().astimezone().isoformat(timespec='seconds')


def atomic_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    os.replace(temporary, path)


def average_thickness(results):
    comparison = results.get('thickness_comparison') or {}
    values = comparison.get('values_um') or []
    finite = [value for value in values if type(value) in (int, float) and math.isfinite(value)]
    return fmean(finite) if finite else None


class SessionArchive:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.working = self.root / 'working'
        self.archives = self.root / 'archives'
        self.working.mkdir(parents=True, exist_ok=True)
        self.archives.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(str(self.root / 'index.sqlite3'))
        self.db.execute('''CREATE TABLE IF NOT EXISTS sessions (
            session_id TEXT PRIMARY KEY, gearbox_model TEXT NOT NULL,
            started_at TEXT NOT NULL, finished_at TEXT, status TEXT NOT NULL,
            verdict TEXT NOT NULL, archive_path TEXT)''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS cleaned_sessions (
            session_id TEXT PRIMARY KEY REFERENCES sessions(session_id), cleaned_at TEXT NOT NULL)''')
        self.db.commit()
        self.current = None
        self.manifest = None

    def start(self, gearbox_model, standard):
        model = gearbox_model.strip()
        if not model:
            raise ValueError('请先选择当前变速箱型号')
        if self.current:
            raise ValueError('当前检测尚未归档')
        identity = datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid4().hex[:8]
        folder = self.working / identity
        folder.mkdir()
        self.current = folder
        self.manifest = {
            'schema': 'gearbox_inspection_session_v1', 'session_id': identity,
            'gearbox_model': model, 'started_at': stamp(), 'finished_at': None,
            'status': '进行中', 'verdict': '未判定', 'thickness_standard_um': standard,
            'images': {}, 'artifacts': {}, 'results': {}, 'robot': {}, 'retention_months_minimum': 6,
        }
        atomic_json(folder / 'manifest.json', self.manifest)
        self.db.execute('INSERT INTO sessions VALUES (?,?,?,?,?,?,?)',
                        (identity, model, self.manifest['started_at'], None, '进行中', '未判定', None))
        self.db.commit()
        self.event('任务创建', {'gearbox_model': model, 'standard_um': standard})
        return identity

    def event(self, message, fields=None):
        if not self.current:
            return
        value = {'time': stamp(), 'message': message, 'fields': fields or {}}
        with (self.current / 'events.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(value, ensure_ascii=False) + '\n')
            stream.flush()
            os.fsync(stream.fileno())

    def image(self, key, source):
        if not self.current:
            return
        source = Path(source)
        if not source.is_file():
            raise FileNotFoundError(str(source))
        safe_key = re.sub(r'[^A-Za-z0-9_-]', '_', key)
        relative = Path('images') / (safe_key + source.suffix.lower())
        target = self.current / relative
        target.parent.mkdir(exist_ok=True)
        shutil.copy2(source, target)
        digest = hashlib.sha256(target.read_bytes()).hexdigest()
        self.manifest['images'][key] = {'path': str(relative), 'sha256': digest, 'source': str(source)}
        atomic_json(self.current / 'manifest.json', self.manifest)
        self.event('图像入档', {'key': key, 'sha256': digest})

    def result(self, key, value):
        if not self.current:
            return
        self.manifest['results'][key] = value
        atomic_json(self.current / 'manifest.json', self.manifest)
        self.event('检测结果更新', {'item': key})

    def artifact(self, key, source):
        if not self.current:
            return
        source = Path(source)
        if not source.is_file():
            raise FileNotFoundError(str(source))
        relative = Path('outputs') / source.name
        target = self.current / relative
        target.parent.mkdir(exist_ok=True)
        shutil.copy2(source, target)
        self.manifest['artifacts'][key] = {
            'path': str(relative), 'sha256': hashlib.sha256(target.read_bytes()).hexdigest(),
        }
        atomic_json(self.current / 'manifest.json', self.manifest)
        self.event('结果文件入档', {'key': key})

    def robot(self, value):
        if self.current:
            self.manifest['robot'].update(value)
            atomic_json(self.current / 'manifest.json', self.manifest)

    def finish(self, status, verdict):
        if not self.current:
            raise ValueError('没有正在进行的检测')
        manifest = self.manifest
        manifest['finished_at'] = stamp()
        manifest['status'] = status
        manifest['verdict'] = verdict
        self.event('任务归档', {'status': status, 'verdict': verdict})
        report = [
            '变速箱检测报告',
            '检测编号：' + manifest['session_id'],
            '变速箱型号：' + manifest['gearbox_model'],
            '开始时间：' + manifest['started_at'],
            '结束时间：' + manifest['finished_at'],
            '任务状态：' + status,
            '综合判定：' + verdict,
            '膜厚标准（μm）：' + json.dumps(manifest['thickness_standard_um'], ensure_ascii=False),
            '', '检测结果：',
        ]
        report += [k + '：' + json.dumps(v, ensure_ascii=False) for k, v in manifest['results'].items()]
        report += ['', '图像清单：']
        report += [k + '：' + v['path'] + ' SHA256=' + v['sha256'] for k, v in manifest['images'].items()]
        report += ['', '结果文件清单：']
        report += [k + '：' + v['path'] + ' SHA256=' + v['sha256'] for k, v in manifest['artifacts'].items()]
        (self.current / 'report.txt').write_text('\n'.join(report) + '\n', encoding='utf-8')
        atomic_json(self.current / 'manifest.json', manifest)
        month = self.archives / manifest['started_at'][:4] / manifest['started_at'][5:7]
        month.mkdir(parents=True, exist_ok=True)
        destination = month / (manifest['session_id'] + '.zip')
        temporary = destination.with_suffix('.zip.tmp')
        with zipfile.ZipFile(temporary, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
            for file in sorted(self.current.rglob('*')):
                if file.is_file():
                    archive.write(file, str(file.relative_to(self.current)))
        with zipfile.ZipFile(temporary) as archive:
            if archive.testzip() is not None:
                raise ValueError('归档校验失败')
        os.replace(temporary, destination)
        digest = hashlib.sha256(destination.read_bytes()).hexdigest()
        destination.with_suffix('.zip.sha256').write_text(digest + '  ' + destination.name + '\n', encoding='ascii')
        self.db.execute('UPDATE sessions SET finished_at=?,status=?,verdict=?,archive_path=? WHERE session_id=?',
                        (manifest['finished_at'], status, verdict, str(destination), manifest['session_id']))
        self.db.commit()
        self.current = None
        self.manifest = None
        return destination

    def history(self, *, cleaned=False):
        return self.db.execute(
            'SELECT s.session_id,s.gearbox_model,s.started_at,s.status,s.verdict,s.archive_path '
            'FROM sessions AS s LEFT JOIN cleaned_sessions AS c ON s.session_id=c.session_id '
            'WHERE (c.session_id IS NOT NULL)=? ORDER BY s.started_at DESC,s.session_id DESC',
            (cleaned,),
        ).fetchall()

    def set_cleaned(self, identities, *, cleaned):
        active = self.current.name if self.current is not None else None
        targets = [(identity,) for identity in dict.fromkeys(identities) if identity != active]
        with self.db:
            if cleaned:
                return self.db.executemany(
                    'INSERT OR IGNORE INTO cleaned_sessions '
                    'SELECT session_id,? FROM sessions WHERE session_id=?',
                    [(stamp(), identity) for (identity,) in targets],
                ).rowcount
            return self.db.executemany(
                'DELETE FROM cleaned_sessions WHERE session_id=?', targets
            ).rowcount

    def archive_file(self, record):
        _, _, started, _, _, original = record
        if not original:
            return None
        expected = self.archives / started[:4] / started[5:7] / Path(original).name
        if expected.is_file():
            return expected
        path = Path(original)
        return path if path.is_file() else None

    def close(self):
        self.db.close()
