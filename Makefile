# Workspace commands. The rules live in src/magis_bringup/Makefile (make help).
# A real file, not a symlink: symlinks break on Windows, ZIP downloads and core.symlinks=false.
include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))src/magis_bringup/Makefile
