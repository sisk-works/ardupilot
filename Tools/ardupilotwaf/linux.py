# encoding: utf-8

"""
Waf tool for Linux build

AP_FLAKE8_CLEAN
"""

import os
import sys
import traceback

import boards

import hal_common

from waflib.TaskGen import after_method
from waflib.TaskGen import feature

sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../libraries/AP_HAL_Linux/hwdef/scripts'))
import linux_hwdef  # noqa: E402


# cargo target for each toolchain, None is the build machine
RUST_TARGETS = {
    'native': None,
    'aarch64-linux-gnu': 'aarch64-unknown-linux-gnu',
    'arm-linux-gnueabihf': 'arm-unknown-linux-gnueabihf',
}


@feature('linux_ap_program')
@after_method('process_source')
def linux_firmware(self):
    pass


@feature('linux_ap_program')
@after_method('apply_link')
def linux_link_rust(self):
    '''link the object file of libraries/AP_HAL_Linux/rust'''
    if self.env.AP_LINUX_RUST:
        self.link_task.set_inputs(self.bld.bldnode.find_or_declare('rust/ap_linux_rust.o'))


def configure(cfg):

    def srcpath(path):
        return cfg.srcnode.make_node(path).abspath()

    def bldpath(path):
        return bldnode.make_node(path).abspath()

    env = cfg.env
    bldnode = cfg.bldnode.make_node(cfg.variant)
    env.SRCROOT = srcpath('')
    env.BUILDROOT = bldpath('')

    def srcpath(path):
        return cfg.srcnode.make_node(path).abspath()

    def bldpath(path):
        return bldnode.make_node(path).abspath()
    env.AP_PROGRAM_FEATURES += ['linux_ap_program']

    try:
        hwdef_obj = generate_hwdef_h(env)
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        cfg.fatal("Failed to process hwdef.dat")
    hal_common.process_hwdef_results(cfg, hwdef_obj)

    if cfg.options.enable_linux_rust:
        env.AP_LINUX_RUST = 1
    if env.AP_LINUX_RUST:
        configure_rust(cfg)


def configure_rust(cfg):
    '''find cargo and the target of the board'''
    env = cfg.env
    cfg.find_program('cargo', var='CARGO')
    toolchain = cfg.options.toolchain or env.TOOLCHAIN or 'arm-linux-gnueabihf'
    if toolchain not in RUST_TARGETS:
        cfg.fatal("No Rust target for toolchain %s" % toolchain)
    target = RUST_TARGETS[toolchain]
    env.AP_LINUX_RUST_ARGS = ['--target', target] if target else []
    env.AP_LINUX_RUST_LIB = '%srelease/libap_linux_rust.a' % (target + '/' if target else '')
    env.append_value('DEFINES', 'AP_LINUX_RUST_ENABLED=1')


def build(bld):
    '''build libraries/AP_HAL_Linux/rust'''
    if not bld.env.AP_LINUX_RUST:
        return
    workspace = bld.srcnode.find_dir('libraries/AP_HAL_Linux/rust')
    target_dir = bld.bldnode.make_node('rust').abspath()
    lib = os.path.join(target_dir, bld.env.AP_LINUX_RUST_LIB)
    cmd = bld.env.CARGO + [
        'build', '--release', '--locked', '--offline', '--quiet', '--package', 'ap-linux-rust',
        '--manifest-path', workspace.find_node('Cargo.toml').abspath(),
        '--target-dir', target_dir,
    ] + bld.env.AP_LINUX_RUST_ARGS

    def cargo(task):
        ret = task.exec_command(cmd)
        if ret != 0:
            return ret
        # The library also has the Rust versions of sqrtf(), fmodf() and more.
        # The linker would use them in place of the C library, so take our
        # object file only.
        objects = [name for name in bld.cmd_and_log(bld.env.AR + ['t', lib], quiet=True).split()
                   if name.startswith('ap_linux_rust-')]
        if len(objects) != 1:
            bld.fatal("%s must have one object file, but has %s" % (lib, objects))
        with open(task.outputs[0].abspath(), 'wb') as f:
            return task.exec_command(bld.env.AR + ['p', lib, objects[0]], stdout=f)

    bld(
        rule=cargo,
        name='ap_linux_rust',
        group='dynamic_sources',
        source=workspace.ant_glob('**/*.rs **/*.toml Cargo.lock'),
        target='rust/ap_linux_rust.o',
        vars=['CARGO', 'AP_LINUX_RUST_ARGS'],
        color='CYAN',
    )


def generate_hwdef_h(env):
    '''run linux_hwdef.py'''
    hwdef_dir = os.path.join(env.SRCROOT, 'libraries/AP_HAL_Linux/hwdef')

    if len(env.HWDEF) == 0:
        env.HWDEF = os.path.join(hwdef_dir, env.BOARD, 'hwdef.dat')
    hwdef_out = env.BUILDROOT
    if not os.path.exists(hwdef_out):
        os.mkdir(hwdef_out)
    hwdef = [env.HWDEF]
    if env.HWDEF_EXTRA:
        hwdef.append(env.HWDEF_EXTRA)

    hwdef_obj = linux_hwdef.LinuxHWDef(
        outdir=hwdef_out,
        hwdef=hwdef,
        build_option_defines=boards.build_option_defines(env.OPTIONS),
        quiet=False,
    )
    hwdef_obj.run()

    return hwdef_obj


def pre_build(bld):
    '''pre-build hook to change dynamic sources'''
    if bld.env.HAL_NUM_CAN_IFACES:
        bld.get_board().with_can = True
    if bld.env.WITH_LITTLEFS:
        bld.get_board().with_littlefs = True
