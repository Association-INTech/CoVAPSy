import math
import genesis as gs


class Car:
    def __init__(self, scene, pos=(0, 0, 0.07), angle=0):
        self.x, self.y, self.z = pos
        self.angle = angle

        self.body = scene.add_entity(gs.morphs.Box(size=(0.395, 0.186, 0.131),pos=pos,euler=(0, 0, math.degrees(angle)),fixed=True),surface=gs.surfaces.Smooth(color=(0.2, 0.4, 1.0)))

        self.lidar = scene.add_sensor(
            gs.sensors.Raycaster(
                pattern=gs.sensors.SphericalPattern(fov=(270.0, 0.0),n_points=(1080, 1)),
                entity_idx=self.body.idx,
                pos_offset=(0.0675, 0, 0.08),
                min_range=0.1,
                max_range=30.0,
                return_points=True,
                draw_debug=True
            )
        )

    def drive(self, speed, steering, dt=0.01):
        v = speed / 3.6
        steering = max(-0.4, min(0.4, steering))

        self.x += v*math.cos(self.angle)*dt
        self.y += v*math.sin(self.angle)*dt
        self.angle -= v / 0.258*math.tan(steering)*dt

        self.body.set_pos((self.x, self.y, self.z))
        self.body.set_quat((math.cos(self.angle / 2),0, 0,math.sin(self.angle / 2)))

    def get_position(self):
        return self.body.get_pos()
    def get_lidar(self):
        return self.lidar.read().distances.squeeze(-1).flip(-1)