# docker

`Dockerfile.ci` is the shared CI and development image, built for amd64 and arm64 by
`.github/workflows/docker.yml`. On the Jetson, Jazzy runs natively, so the image is optional there.
Everything here is a shared area: say so in the PR and announce the merge.
