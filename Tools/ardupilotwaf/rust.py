# encoding: utf-8

"""
Waf tool for the Rust code in libraries/AP_Rust

A board has "env AP_LINUX_RUST 1" (Linux boards) or "env AP_VESC_RUST 1" in its
hwdef.dat, or the user gives --enable-linux-rust or --enable-vesc-rust. SITL has
it when cargo is there. The linker gets one object file.

AP_FLAKE8_CLEAN
"""

import os
import platform
import re
import subprocess

from waflib import Errors
from waflib.TaskGen import after_method
from waflib.TaskGen import feature

# cargo target for each toolchain, None is the build machine
RUST_TARGETS = {
    'native': None,
    'aarch64-linux-gnu': 'aarch64-unknown-linux-gnu',
    'arm-linux-gnueabihf': 'arm-unknown-linux-gnueabihf',
    # Cortex-M4 and M7 with hard float
    'arm-none-eabi': 'thumbv7em-none-eabihf',
}

# the same as rust-version in the Cargo.toml of these crates in libraries/AP_Rust
RUST_VERSION = {
    'ap_vesc_rust': (1, 82),
    'ap_linux_rust': (1, 88),
}


@feature('linux_ap_program', 'ch_ap_program', 'sitl_ap_program')
@after_method('apply_link')
def link_rust(self):
    '''link the object file of libraries/AP_Rust'''
    if self.env.AP_RUST_CRATE:
        self.link_task.set_inputs(self.bld.bldnode.find_or_declare('rust/%s.o' % self.env.AP_RUST_CRATE))


def problem(cfg, target, crate='ap_vesc_rust'):
    '''text that says why this computer can not build the Rust code, or None'''
    if not cfg.find_program('cargo', var='CARGO', mandatory=False):
        return 'cargo not found'
    try:
        version = subprocess.check_output(['rustc', '--version'], text=True)
        numbers = tuple(int(n) for n in re.search(r'(\d+)\.(\d+)', version).groups())
        if numbers < RUST_VERSION[crate]:
            return 'Rust %u.%u is necessary, found %u.%u' % (RUST_VERSION[crate] + numbers)
        args = ['--target', target] if target else []
        lib = subprocess.check_output(['rustc', '--print', 'target-libdir'] + args, text=True).strip()
    except (OSError, subprocess.CalledProcessError, AttributeError) as e:
        return 'rustc does not run: %s' % e
    if not os.path.isdir(lib):
        return 'the Rust target is not installed, run: rustup target add %s' % target
    return None


def setup(cfg, toolchain, linux=False):
    '''called by the tools of the boards when hwdef.dat is in cfg.env'''
    env = cfg.env
    if toolchain not in RUST_TARGETS:
        cfg.fatal("No Rust target for toolchain %s" % toolchain)
    if toolchain == 'arm-none-eabi' and env.CORTEX not in ('cortex-m4', 'cortex-m7'):
        cfg.fatal("No Rust target for %s" % env.CORTEX)
    target = RUST_TARGETS[toolchain]
    crate = 'ap_linux_rust' if linux else 'ap_vesc_rust'
    error = problem(cfg, target, crate)
    if error:
        cfg.fatal("libraries/AP_Rust: %s" % error)
    env.AP_RUST_CRATE = crate
    env.AP_RUST_ARGS = ['--target', target] if target else []
    env.AP_RUST_LIB = '%srelease/lib%s.a' % (target + '/' if target else '', crate)
    env.append_value('DEFINES', 'AP_VESC_RUST_ENABLED=1')
    if linux:
        env.append_value('DEFINES', 'AP_LINUX_RUST_ENABLED=1')


def setup_vesc(cfg, toolchain, automatic=False):
    '''Rust code of the VESC driver. automatic: use it when this computer can build it'''
    if cfg.options.disable_vesc_rust or cfg.env.AP_PERIPH or cfg.env.BOOTLOADER:
        return
    if cfg.options.enable_vesc_rust or cfg.env.AP_VESC_RUST:
        setup(cfg, toolchain)
    elif automatic:
        error = problem(cfg, RUST_TARGETS.get(toolchain))
        if error is None:
            setup(cfg, toolchain)
        cfg.msg('VESC driver', error or 'yes', color='YELLOW' if error else 'GREEN')


def setup_sitl(cfg):
    '''a normal build for this computer only'''
    toolchain = cfg.options.toolchain or cfg.env.TOOLCHAIN or 'native'
    normal = toolchain == 'native' and not cfg.options.force_32bit and platform.system() == 'Linux'
    setup_vesc(cfg, toolchain, automatic=normal)
    # SITL stops at a division by 0. In a vector the compiler divides the unused
    # parts too, and they can be 0
    cfg.env.append_value('AP_RUST_ARGS', [
        '--config', 'build.rustflags=["-C", "no-vectorize-loops", "-C", "no-vectorize-slp"]'])


def build(bld):
    '''build libraries/AP_Rust'''
    crate = bld.env.AP_RUST_CRATE
    workspace = bld.srcnode.find_dir('libraries/AP_Rust')
    target_dir = bld.bldnode.make_node('rust').abspath()
    lib = os.path.join(target_dir, bld.env.AP_RUST_LIB)
    cmd = bld.env.CARGO + [
        'build', '--release', '--locked', '--offline', '--quiet', '--package', crate.replace('_', '-'),
        '--manifest-path', workspace.find_node('Cargo.toml').abspath(),
        '--target-dir', target_dir,
    ] + bld.env.AP_RUST_ARGS

    def cargo(task):
        ret = task.exec_command(cmd)
        if ret != 0:
            return ret
        # The library also has the Rust versions of sqrtf(), memcpy() and more.
        # The linker would use them in place of the C library, so take our
        # object file only.
        objects = [name for name in bld.cmd_and_log(bld.env.AR + ['t', lib], quiet=True).split()
                   if name.startswith(crate + '-')]
        if len(objects) != 1:
            raise Errors.WafError("%s must have one object file, but has %s" % (lib, objects))
        with open(task.outputs[0].abspath(), 'wb') as f:
            return task.exec_command(bld.env.AR + ['p', lib, objects[0]], stdout=f)

    bld(
        rule=cargo,
        name=crate,
        group='dynamic_sources',
        source=workspace.ant_glob('**/*.rs **/*.toml Cargo.lock'),
        target='rust/%s.o' % crate,
        vars=['CARGO', 'AP_RUST_ARGS'],
        color='CYAN',
    )
