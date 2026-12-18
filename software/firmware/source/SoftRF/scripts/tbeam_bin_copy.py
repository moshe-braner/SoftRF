import glob
import os
import shutil
import sys
from os.path import basename, join

Import("env")


def copy_bin(source, target, env):
    bin_path = target[0].get_abspath()
    name = env.subst("$PROGNAME")
    project_dir = env.subst("$PROJECT_DIR")
    dest = join(project_dir, f"{name}.bin")
    shutil.copyfile(bin_path, dest)
    print(f"Copied {name} to {project_dir}")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", copy_bin)
