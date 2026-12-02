"""Launcher options without starting simulation resources."""
from collections.abc import Sequence
from dataclasses import dataclass
import math
from pathlib import Path

import click
from bullet_simulation_protocol import validate_endpoint
from bullet_simulation_protocol.state import DEFAULT_CONTROL_ENDPOINT


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def _checkout_asset(relative_path: str) -> Path | None:
    """Use source-checkout defaults without assuming they exist in a wheel."""
    candidate = PROJECT_ROOT / relative_path
    return candidate if candidate.is_file() else None


DEFAULT_SITL_BINARY = _checkout_asset('bin/betaflight_mavlink_gps_SITL.elf')
DEFAULT_SITL_PROFILE = _checkout_asset('configs/betaflight-mavlink.config')
DEFAULT_SITL_GPS_PROFILE = _checkout_asset('configs/betaflight-mavlink-gps.config')
DEFAULT_RENDER_CONFIG = _checkout_asset('external_render/configs/physics.json')
DEFAULT_RENDERER = _checkout_asset('external_render/dist/linux-x86_64/render')


@dataclass(frozen=True, slots=True)
class Options:
    sitl: bool = True
    render: bool = True
    sitl_binary: Path | None = DEFAULT_SITL_BINARY
    sitl_profile: Path | None = DEFAULT_SITL_PROFILE
    render_config: Path | None = DEFAULT_RENDER_CONFIG
    renderer: Path | None = DEFAULT_RENDERER
    renderer_backend: str = 'godot'
    physics_backend: str = 'pybullet'
    target_scene: bool = False
    render_monitor: str | None = None
    render_half: str | None = None
    isaac_headless: bool = False
    world: Path | None = None
    image_transport: str = 'shm'
    target_usd: Path | None = None
    target_scale: float = 1.0
    gps: bool = False
    simulation_control_endpoint: str = DEFAULT_CONTROL_ENDPOINT


def positive_scale(value: str) -> float:
    try:
        scale = float(value)
    except (TypeError, ValueError) as error:
        raise click.BadParameter('must be a positive finite number') from error
    if not math.isfinite(scale) or scale <= 0:
        raise click.BadParameter('must be a positive finite number')
    return scale


class CliParser:
    def parse(self, argv: Sequence[str] | None = None) -> Options | int:
        @click.command()
        @click.option('--sitl/--no-sitl', default=True, help='Start Betaflight SITL (external controller owns MSP).')
        @click.option('--render/--no-render', default=True, help='Start a renderer.')
        @click.option('--sitl-binary', type=click.Path(dir_okay=False, path_type=Path), default=DEFAULT_SITL_BINARY)
        @click.option('--sitl-profile', type=click.Path(exists=True, dir_okay=False, path_type=Path))
        @click.option('--gps/--no-gps', default=False,
                      help='Enable Betaflight virtual GPS; --no-gps still sends test latitude/longitude in FDM.')
        @click.option('--render-config', type=click.Path(exists=True, dir_okay=False, path_type=Path),
                      default=DEFAULT_RENDER_CONFIG)
        @click.option('--renderer', type=click.Path(dir_okay=False, path_type=Path), default=DEFAULT_RENDERER)
        @click.option('--renderer-backend', type=click.Choice(['godot', 'isaac']), default='godot',
                      help='Rendering backend: godot (default) or isaac (Isaac Sim 6.2).')
        @click.option('--physics-backend', type=click.Choice(['pybullet', 'isaac']), default='pybullet',
                      help='Physics engine: pybullet (default) or isaac (Isaac Sim PhysX, headless).')
        @click.option('--target-scene', is_flag=True, help='Enable the red-truck physics collider and contact event.')
        @click.option('--render-monitor', help='XRandR monitor name for the Godot window (e.g. DP-1-0).')
        @click.option('--render-half', type=click.Choice(['top', 'bottom']),
                      help='Use the top or bottom half of --render-monitor.')
        @click.option('--isaac-headless', is_flag=True, help='Run Isaac Sim without a GUI window.')
        @click.option('--world', type=click.Path(exists=True, dir_okay=False, path_type=Path),
                      help='USD world file for Isaac renderer.')
        @click.option('--image-transport', type=click.Choice(['shm', 'jpeg']), default='shm',
                      help='Image transport: shm (shared memory, default) or jpeg (JPEG over ZMQ).')
        @click.option('--target-usd', type=click.Path(exists=True, dir_okay=False, path_type=Path),
                      help='USD file to use as the target object instead of the default red boxes.')
        @click.option('--simulation-control-endpoint', default=DEFAULT_CONTROL_ENDPOINT,
                      help='Loopback ZeroMQ simulation command endpoint.')
        @click.option('--target-scale', type=positive_scale, default=1.0, help='Uniform scale factor for the simulation world.')
        def command(sitl, render, sitl_binary, sitl_profile, gps, render_config, renderer, renderer_backend,
                    physics_backend, target_scene, render_monitor, render_half, isaac_headless, world,
                    image_transport, target_usd, simulation_control_endpoint, target_scale):
            """Run a drone simulation with optional SITL and rendering."""
            if sitl_profile is None:
                sitl_profile = DEFAULT_SITL_GPS_PROFILE if gps else DEFAULT_SITL_PROFILE
            if target_scene and (not sitl or not render):
                raise click.UsageError('--target-scene requires --sitl and --render')
            if render_half and not render_monitor:
                raise click.UsageError('--render-half requires --render-monitor')
            if sitl and (sitl_binary is None or sitl_profile is None):
                raise click.UsageError('SITL requires --sitl-binary and --sitl-profile')
            if render and renderer_backend == 'godot' and (renderer is None or render_config is None):
                raise click.UsageError('Godot rendering requires --renderer and --render-config')
            if render and renderer_backend == 'isaac' and render_config is None:
                raise click.UsageError('Isaac rendering requires --render-config')
            if isaac_headless and renderer_backend != 'isaac':
                raise click.UsageError('--isaac-headless requires --renderer-backend isaac')
            if world and renderer_backend != 'isaac':
                raise click.UsageError('--world requires --renderer-backend isaac')
            try:
                validate_endpoint(simulation_control_endpoint)
            except ValueError as error:
                raise click.UsageError(str(error)) from error
            if target_usd and renderer_backend != 'isaac':
                raise click.UsageError('--target-usd requires --renderer-backend isaac')
            if target_scale <= 0:
                raise click.UsageError('--target-scale must be greater than 0')
            return Options(sitl, render, sitl_binary, sitl_profile, render_config, renderer, renderer_backend,
                           physics_backend, target_scene, render_monitor, render_half, isaac_headless, world,
                           image_transport, target_usd, target_scale, gps, simulation_control_endpoint)

        return command.main(args=argv, prog_name='launcher', standalone_mode=False)
