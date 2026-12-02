# Workspace commands. The rules live in docker/Makefile (make help).
# A real file, not a symlink: symlinks break on Windows, ZIP downloads and core.symlinks=false.
include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))docker/Makefile
