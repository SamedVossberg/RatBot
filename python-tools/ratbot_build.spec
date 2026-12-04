# -*- mode: python ; coding: utf-8 -*-
"""
PyInstaller spec file for RatBot single-file executable.

Usage:
    pyinstaller ratbot_build.spec

Output:
    dist/ratbot.exe - Single file executable
"""

from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs

block_cipher = None

a = Analysis(
    ['ratbot/operate.py'],
    pathex=[],
    binaries=collect_dynamic_libs('mujoco'),
    datas=[
        ('docs/poses/q8/*.png', 'docs/poses/q8'),
        ('docs/poses/biomimetic/*.png', 'docs/poses/biomimetic'),
        ('docs/Instruction_Default.jpg', 'docs'),
        ('docs/Instruction_Joystick.jpg', 'docs'),
        ('ratbot/gaits/*.json', 'gaits'),    # learned gait tables, squro_gait.GAIT_DIR
        ('ratbot/model/rat_robot.xml', 'model'),         # 3D view, robot_view.MODEL_DIR
        ('ratbot/model/meshes/*.stl', 'model/meshes'),
    ] + collect_data_files('mujoco'),
    hiddenimports=[
        'numpy',
        'scipy',
        'scipy.optimize',
        'pygame',
        'serial',
        'serial.tools',
        'serial.tools.list_ports',
        'mujoco',
    ],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[
        'matplotlib',  # Exclude archived graphing library
        'PIL',
        'pillow',
        'sympy',
    ],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=block_cipher,
    noarchive=False,
)

pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name='ratbot',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=True,  # Show console for logging output
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=None,  # Add icon path here if you have one
)
