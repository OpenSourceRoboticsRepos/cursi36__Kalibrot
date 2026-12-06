# Kalibrot (IROS 2021) -- robot kinematic (DH) calibration, run in GNU Octave instead of MATLAB.
#
# Build:  docker build --progress=plain -t osrr/cursi36__kalibrot:demo .
# Run:    docker run --rm --name osrr_kalibrot osrr/cursi36__kalibrot:demo
#         (simulated tests + real KUKA iiwa calibration, ends with "[demo] RESULT: PASS|FAIL")
#         docker run --rm -e SKIP_SIM=1 -e KALIBROT_SUBSAMPLE=10 osrr/cursi36__kalibrot:demo   # quicker
#         docker run --rm -it osrr/cursi36__kalibrot:demo octave-cli   # interactive (then: pkg load optim)
#
# MATLAB -> Octave notes (all done on a copy in /opt/kalibrot, upstream files untouched):
#  - quadprog from the Octave 'optim' package; optimoptions() and mse() provided as tiny shims
#    in /opt/kalibrot_shims (docker/shims).
#  - docker/patch_octave.py rewrites MATLAB string-class concatenation/comparison, skips the
#    unused Symbolic-Toolbox model in the RobotKinematics constructor, and disables plotting
#    in tests (VisualizeResults needs Peter Corke's Robotics Toolbox).
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      octave octave-optim python3 && \
    rm -rf /var/lib/apt/lists/*
COPY . /opt/kalibrot
RUN mkdir -p /opt/kalibrot_shims && cp /opt/kalibrot/docker/shims/*.m /opt/kalibrot/docker/*.m /opt/kalibrot_shims/ && \
    python3 /opt/kalibrot/docker/patch_octave.py /opt/kalibrot && \
    octave-cli -q --eval "pkg load optim; disp(which('quadprog')); disp(version())"
ENV KALIBROT_ROOT=/opt/kalibrot
WORKDIR /opt/kalibrot
CMD ["/opt/kalibrot/docker/run_demo.sh"]
