"""Fixed-base URDF profiles for kinematic editing, independent of AdultSize Player."""
from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


def mesh_path(source, uri):
    if uri.startswith('package://'):
        package, _, relative = uri[10:].partition('/')
        candidates = []
        for parent in list(source.parents)[:4]:
            candidates.append(parent / package / relative)
            if parent.name == package or (parent / 'package.xml').exists():
                candidates.append(parent / relative)
        candidates.extend(Path(p) / 'share' / package / relative
                          for p in os.getenv('AMENT_PREFIX_PATH', '').split(os.pathsep) if p)
        candidates.extend([source.parent / relative, source.parent.parent / relative])
    else:
        candidates = [source.parent / uri.removeprefix('file://')]
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise ValueError(f'Mesh tidak ditemukan: {uri}\nSertakan folder meshes dari paket URDF.')


def mesh_asset(path):
    """Use MuJoCo's binary mesh format for large or ASCII STL files."""
    raw = path.read_bytes()
    suffix = path.suffix.lower()
    if suffix == '.stl':
        count = int.from_bytes(raw[80:84], 'little')
        if len(raw) != 84 + 50 * count or count > 200000:
            import trimesh
            mesh = trimesh.load_mesh(path, process=False)
            header = np.array([len(mesh.vertices), 0, 0, len(mesh.faces)], dtype='<i4')
            return '.msh', (header.tobytes() + mesh.vertices.astype('<f4').tobytes()
                            + mesh.faces.astype('<i4').tobytes())
    return suffix, raw


class UrdfProfile:
    def __init__(self, filename):
        source = Path(filename).resolve()
        root = ET.parse(source).getroot()
        if root.tag != 'robot':
            raise ValueError('Pilih URDF dengan elemen robot. Ekspor Xacro menjadi URDF dahulu.')
        self.name = root.get('name') or source.stem
        joints = {}
        followers = {}
        for joint in root.findall('joint'):
            kind = joint.get('type')
            if kind == 'fixed':
                continue
            name = joint.attrib['name']
            if kind not in ('continuous', 'revolute'):
                raise ValueError(f'{name}: tipe {kind} belum didukung untuk kontrol sudut.')
            if name in joints:
                raise ValueError(f'Nama sendi ganda: {name}')
            mimic = joint.find('mimic')
            if mimic is not None:
                followers[name] = (mimic.attrib['joint'], float(mimic.get('multiplier', 1)),
                                   float(mimic.get('offset', 0)))
                joint.remove(mimic)
            limit = joint.find('limit')
            if kind == 'continuous':
                low, high = -180., 180.
            elif limit is not None and 'lower' in limit.attrib and 'upper' in limit.attrib:
                low, high = [math.degrees(float(limit.get(k))) for k in ('lower', 'upper')]
            else:
                raise ValueError(f'Batas sudut {name} tidak lengkap.')
            if not (-1e6 < low <= high < 1e6):
                raise ValueError(f'Batas sudut {name} tidak valid.')
            joints[name] = (low, high)

        # A transmission identifies commanded joints. Otherwise expose independent hinges.
        declared = {j.get('name') for j in root.findall('transmission/joint')}
        declared.update(j.get('name') for j in root.findall('ros2_control/joint')
                        if j.find('command_interface') is not None)
        self.controls = []
        self.neutral = {}
        for name, (lo, hi) in joints.items():
            neutral = min(hi, max(lo, 0.))
            self.neutral[name] = math.radians(neutral)
            if name in followers or lo == hi or (declared and name not in declared):
                continue
            self.controls.append(dict(id=len(self.controls)+1, name=name, group='Sendi URDF',
                                      min_deg=lo, max_deg=hi, default=neutral))
        if not self.controls:
            raise ValueError('Tidak ada sendi putar independen yang dapat dikontrol.')
        self.followers = []
        while followers:
            ready = [n for n, (parent, _, _) in followers.items()
                     if parent in joints and parent not in followers]
            if not ready:
                raise ValueError('Referensi mimic hilang atau melingkar: ' + ', '.join(followers))
            for n in ready:
                self.followers.append((n, *followers.pop(n)))

        # Only the visual representation is needed for a kinematic preview.
        for link in root.findall('link'):
            if link.find('visual') is not None:
                for collision in link.findall('collision'):
                    link.remove(collision)
        for tag in ('mujoco', 'transmission', 'ros2_control', 'gazebo'):
            for element in root.findall(tag):
                root.remove(element)
        ET.SubElement(ET.SubElement(root, 'mujoco'), 'compiler', discardvisual='false',
                      fusestatic='false', balanceinertia='true', boundmass='0.00001',
                      boundinertia='0.0000001')
        assets, keys = {}, {}
        for mesh in root.iter('mesh'):
            path = mesh_path(source, mesh.attrib['filename'])
            if path not in keys:
                suffix, payload = mesh_asset(path)
                key = f'part_{len(keys)}{suffix}'
                keys[path] = key
                assets[key] = payload
            mesh.set('filename', keys[path])
        self.xml = ET.tostring(root, encoding='unicode')
        self.assets = assets
        self.model = mujoco.MjModel.from_xml_string(self.xml, assets)
        if not self.model.ngeom:
            raise ValueError('URDF tidak memiliki geometri yang dapat ditampilkan.')
        self.address = {name: self.model.joint(name).qposadr[0] for name in joints}

    def climbing_model(self):
        # Keep the original fixed base, aligned to the neutral visual bounds.
        data = mujoco.MjData(self.model)
        self.apply(data, {})
        mujoco.mj_forward(self.model, data)
        rotation = data.geom_xmat.reshape(-1, 3, 3)
        bounds = self.model.geom_aabb
        centers = data.geom_xpos + np.einsum('ijk,ik->ij', rotation, bounds[:, :3])
        half = np.einsum('ijk,ik->ij', abs(rotation), bounds[:, 3:])
        low, high = (centers - half).min(axis=0), (centers + half).max(axis=0)
        origin = -(low + high) / 2
        origin[2] = -low[2]
        scene = mujoco.MjSpec.from_file(str(Path(__file__).with_name('climbing_wall.xml')))
        robot = mujoco.MjSpec.from_string(self.xml, assets=self.assets)
        scene.attach(robot, prefix='urdf_', frame=scene.worldbody.add_frame(pos=origin))
        model = scene.compile()
        if any(model.joint("urdf_" + name).qposadr[0] != addr for name, addr in self.address.items()):
            raise ValueError("Urutan sendi URDF berubah setelah menambahkan arena.")
        return model

    def apply(self, data, angles):
        values = {**self.neutral, **angles}
        for name, parent, multiplier, offset in self.followers:
            values[name] = multiplier * values[parent] + offset
        for name, angle in values.items():
            data.qpos[self.address[name]] = angle
