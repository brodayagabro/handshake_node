from pathlib import Path
from setuptools import setup

# Keep Stage 3 and its local imports, models, scene paths and SDK together.
data = [
    ('share/ament_index/resource_index/packages', ['resource/handshake_node']),
    ('share/handshake_node', ['package.xml', 'README.md', 'requirements.txt']),
]
for folder in [Path('stage3'), *sorted(Path('stage3').rglob('*'))]:
    if not folder.is_dir() or '__pycache__' in folder.parts:
        continue
    files = [str(f) for f in sorted(folder.iterdir()) if f.is_file() and f.suffix != '.pyc']
    if files:
        data.append((f'share/handshake_node/{folder}', files))

setup(
    name='handshake_node',
    version='0.1.0',
    packages=[],
    data_files=data,
    scripts=['scripts/arm_control'],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Neurohumanoid',
    maintainer_email='robotics@example.com',
    description='Fixed-target Unitree G1 Stage 3 handshake action server',
    license='UNLICENSED',
)
