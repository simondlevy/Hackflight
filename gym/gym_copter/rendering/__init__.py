'''
  3D quadcopter rendering using matplotlib

  Supports running step() on auxiliary thread so main thread can be used for
  rendering

  Copyright (c) 2026 Simon D. Levy

  This file is part of Hackflight.

  Hackflight is free software: you can redistribute it and/or modify it under
  the terms of the GNU General Public License as published by the Free
  Software Foundation, either version 3 of the License, or (at your option)
  any later version.

  Hackflight is distributed in the hope that it will be useful, but WITHOUT
  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
  FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
  more details.

  You should have received a copy of the GNU General Public License along with
  Hackflight. If not, see <https://www.gnu.org/licenses/>.
'''

from time import sleep
from threading import Thread
import numpy as np
from matplotlib import pyplot as plt
from matplotlib import animation
from matplotlib.patches import Circle
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
import mpl_toolkits.mplot3d.art3d as art3d
from PIL import Image


def _create_line3d(axes, color):
    '''
    Helper to create object for erasable plotting
    '''
    line3d = axes.plot([], [], [], '-', c=color)[0]
    line3d.set_data([], [])
    return line3d


class _Vehicle:

    VEHICLE_SIZE = 0.5
    PROPELLER_RADIUS = 0.2
    PROPELLER_OFFSET = 0.01

    def __init__(self, ax, showtraj, color='b'):

        self.traj_line = _create_line3d(ax, color)

        self.arms_lines = [_create_line3d(ax, color) for j in range(4)]
        self.props_lines = [_create_line3d(ax, color) for j in range(4)]

        # Support plotting trajectories
        self.showtraj = showtraj

        # Initialize arrays that we will accumulate to plot trajectory
        self.xs = []
        self.ys = []
        self.zs = []

        # For render() support
        self.fig = None

        # Create points for arms
        self.v2 = self.VEHICLE_SIZE / 2
        self.rs = np.linspace(0, self.v2)

        # Create points for propellers
        a = np.linspace(-np.pi, +np.pi)
        self.px = self.PROPELLER_RADIUS * np.sin(a)
        self.py = self.PROPELLER_RADIUS * np.cos(a)

    def update(self, pose):

        x, y, z, phi, theta, psi = pose

        # Adjust for X axis orientation
        theta = -theta

        # Adjust coordinate frame NED => NEU
        z = -z

        # Append position to arrays for plotting trajectory
        self.xs.append(x)
        self.ys.append(y)
        self.zs.append(z)

        # Plot trajectory if indicated
        if self.showtraj:
            self.traj_line.set_data(self.xs, self.ys)
            self.traj_line.set_3d_properties(self.zs)

        # Loop over arms and propellers
        for j in range(4):

            dx = 2 * (j // 2) - 1
            dy = 2 * (j % 2) - 1

            self._set_axes(x, y, z,
                    phi, theta, psi,
                    self.arms_lines[j],
                    dx*self.rs, dy*self.rs, 0)

            self._set_axes(x, y, z,
                    phi, theta, psi,
                    self.props_lines[j],
                    dx*self.v2+self.px, dy*self.v2+self.py,
                    self.PROPELLER_OFFSET)

    def _set_axes(self, x, y, z, phi, theta, psi, axis, xs, ys, dz):

        # Make convenient abbreviations for functions of Euler angles
        cph = np.cos(phi)
        sph = np.sin(phi)
        cth = np.cos(theta)
        sth = np.sin(theta)
        cps = np.cos(psi)
        sps = np.sin(psi)

        # Build rotation matrix:
        # see http://www.kwon3d.com/theory/euler/euler_angles.html, Eqn. 2
        a11 = cth*cps
        a12 = sph*sth*cps + cph*sps
        a21 = -cth*sps
        a22 = -sph*sth*sps + cph*cps
        a31 = sth
        a32 = -sph*cth

        # Rotate coordinates
        xx = a11 * xs + a12 * ys
        yy = a21 * xs + a22 * ys
        zz = a31 * xs + a32 * ys

        # Set axis points
        axis.set_data(x+xx, y+yy)
        axis.set_3d_properties(z+zz+dz)


class ThreeDRenderer:
    '''
    Base class for 3D rendering
    '''

    def __init__(self,
            env,
            threadfun,
            threadargs,
            view_width=1,
            lim=50,
            fps=50,
            label=None,
            showtraj=False,
            viewangles=(30, 120),
            outfile=None):

        # Create thread for running main code
        self.thread = Thread(target=threadfun, args=((env,) + threadargs), daemon=True)

        # Environment will share position with renderer
        self.env = env.unwrapped
        self.env.viewer = self

        # We also support different frame rates
        self.fps = fps

        # Helps us handle window close
        self.open = True

        # Set up figure & 3D axis for animation
        self.fig = plt.figure()
        self.axes = self.fig.add_axes([0, 0, view_width, 1], projection='3d')

        # Set up axis labels
        self.axes.set_xlabel('X (m)')
        self.axes.set_ylabel('Y (m)')
        self.axes.set_zlabel('Z (m)')

        # Set view angles if indicated
        if viewangles is not None:
            self.axes.view_init(*viewangles)

        # Set up formatting for the movie files
        self.writer = None
        self.outfile = outfile
        if self.outfile is not None:
            Writer = animation.writers['ffmpeg']
            self.writer = Writer(fps=15,  # works better than self.fps
                    metadata=dict(artist='Me'),
                    bitrate=1800)

        # Set title to name of environment
        self.axes.set_title(label)

        # Set axis limits
        self.axes.set_xlim((-lim, lim))
        self.axes.set_ylim((-lim, lim))
        self.axes.set_zlim((0, lim))

        # Create a representation of the copter
        self.copter = _Vehicle(self.axes, showtraj)

        self.closed = False

    def start(self):

        self.thread.start()

        # Instantiate the animator
        interval = int(1000/self.fps)
        anim = animation.FuncAnimation(self.fig,
                self._animate,
                interval=interval,
                cache_frame_data=False,
                blit=False)

        # Support window close
        self.fig.canvas.mpl_connect('close_event', self._handle_close)

        # Set up to save a movie if indicated
        if self.outfile is not None:
            anim.save(self.outfile, writer=self.writer)

        # Otherwise, show the display window
        else:
            try:
                plt.show()
            except Exception:
                pass

    def close(self):

        if self.outfile is not None:
            print('Saving %s ...' % self.outfile)
            exit(0)

        self.closed = True

    def render(self, mode):

        # Actual rendering is done on a separate thread
        return None

    def display(self):

        if self.env.done and not self.closed:
            exit(0)

        self.copter.update(self.env.pose)

    def is_open(self):

        return self.open

    def _complete(self):

        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        buf = np.fromstring(self.fig.canvas.tostring_rgb(), dtype=np.uint8)
        w, h = self.fig.canvas.get_width_height()
        buf.shape = w, h, 3

        return np.array(Image.frombytes("RGB", (w, h), buf.tostring()))

    def _handle_close(self, event):

        self.open = False

    def _animate(self, _):

        if not self.closed:

            try:

                # Update the copter animation with vehicle pose
                self.display()

                # Draw everything
                self.fig.canvas.draw()

            except Exception:
                pass


class ThreeDLanderRenderer(ThreeDRenderer):
    '''
    Extends 3D rendering base class by displaying a landing target
    '''
    # Number of target points (arbitrary)
    TARGET_POINTS = 250

    def __init__(self, env, threadfun, threadargs,
            viewangles=None, outfile=None, view_width=1):

        ThreeDRenderer.__init__(self,
                env,
                threadfun,
                threadargs,
                lim=10,
                label='Lander',
                viewangles=viewangles,
                outfile=outfile,
                view_width=view_width)

        self.radius = env.unwrapped.TARGET_RADIUS

        p = Circle((0, 0), self.radius, color='gray', alpha=0.5)
        self.axes.add_patch(p)
        art3d.pathpatch_2d_to_3d(p, zdir='z')

        # Create points for landing zone
        pts = np.linspace(-np.pi, +np.pi, self.TARGET_POINTS)
        self.target_x = np.sin(pts)
        self.target_y = np.cos(pts)
        self.target_z = np.zeros(len(self.target_x))

    def display(self):

        ThreeDRenderer.display(self)

        return ThreeDRenderer._complete(self)


class ThreeDHoverRenderer(ThreeDRenderer):

    def __init__(self, env, threadfun, threadargs,
            viewangles=None, outfile=None, view_width=1):

        ThreeDRenderer.__init__(self,
                env,
                threadfun,
                threadargs,
                lim=10,
                label='Hover',
                viewangles=viewangles,
                outfile=outfile,
                view_width=view_width)
