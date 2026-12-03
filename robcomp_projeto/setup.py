from glob import glob

from setuptools import find_packages, setup

package_name = 'robcomp_projeto'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Andre Leite',
    maintainer_email='andrespl@al.insper.edu.br',
    description='Projeto final - Missoes de Navegacao e Resgate',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'missao = robcomp_projeto.missao:main',
            'garra_simulada = robcomp_projeto.garra_simulada:main',
        ],
    },
)
