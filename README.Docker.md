### Building and running your application

When you're ready, start your application by running:
`docker compose up --build`.

Your application will be available at http://localhost:8000.

### NVIDIA Vulkan / 3D rendering

The MotrixSim WebView renderer uses Vulkan/WGPU for 3D rendering. CUDA being
available is not enough; the container must also be started with NVIDIA graphics
capabilities so `vulkaninfo` can see the NVIDIA GPU instead of `llvmpipe`.

This repository's `compose.yaml` enables:

```yaml
gpus: all
environment:
  NVIDIA_VISIBLE_DEVICES: all
  NVIDIA_DRIVER_CAPABILITIES: graphics,display,compute,utility
```

After rebuilding and recreating the container, verify Vulkan inside the container:

```bash
vulkaninfo --summary | grep -E "deviceName|driverName"
```

Expected output should include the NVIDIA GPU, for example:

```text
deviceName = NVIDIA GeForce RTX 4090
driverName = NVIDIA
```

If it only shows `llvmpipe`, recreate the container with NVIDIA Container Toolkit
graphics support enabled on the host.

### Deploying your application to the cloud

First, build your image, e.g.: `docker build -t myapp .`.
If your cloud uses a different CPU architecture than your development
machine (e.g., you are on a Mac M1 and your cloud provider is amd64),
you'll want to build the image for that platform, e.g.:
`docker build --platform=linux/amd64 -t myapp .`.

Then, push it to your registry, e.g. `docker push myregistry.com/myapp`.

Consult Docker's [getting started](https://docs.docker.com/go/get-started-sharing/)
docs for more detail on building and pushing.

### References
* [Docker's Python guide](https://docs.docker.com/language/python/)