from setuptools import find_packages, setup

setup(
    name='fr3_task_interface',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/fr3_task_interface']),
        ('share/fr3_task_interface', ['package.xml', 'README.md', 'PIPELINE.md']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['task_menu = fr3_task_interface.menu:main',
                                     'queue_check = fr3_task_interface.queue_check:main',
                                     'object_preview = fr3_task_interface.preview:main',
                                     'object_physics_check = fr3_task_interface.physics_check:main',
                                     'grasp_candidates = fr3_task_interface.grasps:main']},
)
