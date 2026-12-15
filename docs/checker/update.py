"""Regenerate the files the URDF checker page reads.

Run after changing the URDF or the linkage tables:

    pip install xacro   # or use the one from ROS 2
    python3 docs/checker/update.py

Writes docs/checker/robot.urdf (xacro output) and docs/checker/linkage.json
(the stroke tables of CRHand_URDF_description/linkage.py). The meshes are read
straight from meshes/.
"""

import json
import os
import shutil
import sys
import tempfile

import xacro

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
PKG = 'CRHand_URDF_description'


def build_urdf():
    with tempfile.TemporaryDirectory() as tmp:
        dst = os.path.join(tmp, PKG)
        shutil.copytree(os.path.join(ROOT, 'urdf'), os.path.join(dst, 'urdf'))
        shutil.copytree(os.path.join(ROOT, 'config'), os.path.join(dst, 'config'))
        for name in os.listdir(os.path.join(dst, 'urdf')):
            path = os.path.join(dst, 'urdf', name)
            with open(path) as f:
                text = f.read()
            with open(path, 'w') as f:
                f.write(text.replace('$(find %s)' % PKG, dst))
        doc = xacro.process_file(os.path.join(dst, 'urdf', 'CRHand_URDF.xacro'))
        return doc.toprettyxml(indent='  ').replace(dst, 'package://' + PKG)


def build_tables():
    sys.path.insert(0, ROOT)
    from CRHand_URDF_description import linkage
    return {'finger': linkage._FINGER, 'thumb_cm': linkage._THUMB_CM, 'thumb_mcp': linkage._THUMB_MCP}


if __name__ == '__main__':
    with open(os.path.join(HERE, 'robot.urdf'), 'w') as f:
        f.write(build_urdf())
    with open(os.path.join(HERE, 'linkage.json'), 'w') as f:
        json.dump(build_tables(), f, separators=(',', ':'))
    print('updated robot.urdf and linkage.json')
