import generation
import genesis as gs
import numpy as np
import matplotlib.pyplot as plt
import cv2

from car import Car


seed, corners, red_blocks, green_blocks = generation.generate_map()
print(red_blocks)
print(green_blocks)

gs.init(backend=gs.gpu)

scene = gs.Scene(
    show_viewer=True,
    sim_options=gs.options.SimOptions(dt=0.01),
    renderer=gs.renderers.BatchRenderer()
)

plane = scene.add_entity(gs.morphs.Plane(),surface=gs.surfaces.Smooth(color=(0.5,0.5,0.5),opacity=1.0,roughness=1))


for k in range(len(red_blocks)):
    pos = red_blocks[k]["position"]
    direction = red_blocks[k]["direction"]
    if red_blocks[k]["couleur"]=="r":
        c=(1.0,0.0,0.0)
    else:
        c=(0.0,1.0,0.0)
    if red_blocks[k]["type"] == "virage":
        if direction==0:
            pos[0]+=0.5
            pos[1]+=0.5
        if direction==1:
            pos[0]+=0.5
            pos[1]-=0.5
        if direction==2:
            pos[0]-=0.5
            pos[1]-=0.5
        if direction==3:
            pos[0]-=0.5
            pos[1]+=0.5
                
        scene.add_entity(
            gs.morphs.Mesh(
                file="virage.obj",
                pos=(pos[0], pos[1], 0.2),
                euler=(0.0, 0.0, direction*(-90)),
                scale=1.0,
                fixed=True),
            surface=gs.surfaces.Smooth(color=c,opacity=1.0,roughness=1)
        )
        
    if red_blocks[k]["type"] == "mur":
        scene.add_entity(
            gs.morphs.Box(
                size=(1.0, 0.1, 0.2),
                pos=(pos[0], pos[1], 0.1),
                euler=(0.0, 0.0, direction * 90),
                fixed=True),
                surface=gs.surfaces.Smooth(color=c,opacity=1.0,roughness=1
            )
        )

for k in range(len(green_blocks)):
    pos = green_blocks[k]["position"]
    direction = green_blocks[k]["direction"]
    if green_blocks[k]["couleur"]=="r":
        c=(1.0,0.0,0.0)
    else:
        c=(0.0,1.0,0.0)
    if green_blocks[k]["type"] == "virage":
        if direction==0:
            pos[0]+=0.5
            pos[1]+=0.5
        if direction==1:
            pos[0]+=0.5
            pos[1]-=0.5
        if direction==2:
            pos[0]-=0.5
            pos[1]-=0.5
        if direction==3:
            pos[0]-=0.5
            pos[1]+=0.5
                
        scene.add_entity(
            gs.morphs.Mesh(
                file="virage.obj",
                pos=(pos[0], pos[1], 0.2),
                euler=(0.0, 0.0, direction*(-90)),
                scale=1.0,
                fixed=True),
            surface=gs.surfaces.Smooth(color=c,opacity=1.0,roughness=1)
        )
        
    if green_blocks[k]["type"] == "mur":
        scene.add_entity(
            gs.morphs.Box(
                size=(1.0, 0.1, 0.2),
                pos=(pos[0], pos[1], 0.1),
                euler=(0.0, 0.0, direction * 90),
                fixed=True),
                surface=gs.surfaces.Smooth(color=c,opacity=1.0,roughness=1
            )
        )
scene.add_light(
    pos=(0.0, 0.0, 10.0),
    dir=(0.3, 0.2, -1.0),
    color=(1.0, 1.0, 1.0),
    intensity=1.0,
    directional=True,
    castshadow=False,
    cutoff=90.0,
)
scene.add_light(
    pos=(0.0, 0.0, 10.0),
    dir=(-0.3, -0.2, -1.0),
    color=(1.0, 1.0, 1.0),
    intensity=1,
    directional=True,
    castshadow=False,
    cutoff=90.0,
)


car = Car(scene, pos=(0, 0, 0.07))

scene.build()
car.camera.attach(car.body.links[0], car.cam_offset)

for i in range(5000):
    car.drive(speed=3, steering=0)
    scene.step()
    car.camera.move_to_attach()

    if i % 1000== 0:
        print(car.get_lidar())
        rgb = car.get_camera_image()
        plt.imsave("curry.png", rgb.cpu().numpy())