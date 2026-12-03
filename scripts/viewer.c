#define _GNU_SOURCE
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static GLFWwindow *viewer;
static int viewer_width = 1800;
static int viewer_height = 1300;

int glfwInit(void) {
  // Use EGL for the camera plugin while keeping the viewer on X11.
  Dl_info caller;
  if (getenv("FABRICS_CAMERA_EGL") && dladdr(__builtin_return_address(0), &caller) &&
      caller.dli_fname && strstr(caller.dli_fname, "libmujoco_ros2_control_plugins_impl.so")) {
    return GLFW_FALSE;
  }
  int (*initialize)(void) = dlsym(RTLD_NEXT, "glfwInit");
  glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
  return initialize();
}

GLFWwindow *glfwCreateWindow(int width, int height, const char *title, GLFWmonitor *monitor,
                             GLFWwindow *share) {
  GLFWwindow *(*create)(int, int, const char *, GLFWmonitor *, GLFWwindow *) =
      dlsym(RTLD_NEXT, "glfwCreateWindow");
  if (monitor || strcmp(title, "MuJoCo") != 0) return create(width, height, title, monitor, share);

  int x = 0, y = 0, work_width = 0, work_height = 0;
  GLFWmonitor *primary = glfwGetPrimaryMonitor();
  if (primary) glfwGetMonitorWorkarea(primary, &x, &y, &work_width, &work_height);
  const int width_limit = work_width > 360 && work_width < 1880 ? work_width - 80 : 1800;
  const int height_limit = work_height > 280 && work_height < 1380 ? work_height - 80 : 1300;
  if (width > width_limit) width = width_limit;
  if (height > height_limit) height = height_limit;
  GLFWwindow *window = create(width, height, title, monitor, share);
  if (window) {
    viewer = window;
    viewer_width = width;
    viewer_height = height;
    glfwSetWindowPos(window, x + 24, y + 48);
    fprintf(stderr, "Viewer layout: %dx%d at (%d,%d); GLFW work area %dx%d\n", width, height,
            x + 24, y + 48, work_width, work_height);
  }
  return window;
}

void glfwSetWindowSize(GLFWwindow *window, int width, int height) {
  void (*resize)(GLFWwindow *, int, int) = dlsym(RTLD_NEXT, "glfwSetWindowSize");
  if (window == viewer) {
    if (width > viewer_width) width = viewer_width;
    if (height > viewer_height) height = viewer_height;
  }
  resize(window, width, height);
}

void glfwSetWindowTitle(GLFWwindow *window, const char *title) {
  void (*set_title)(GLFWwindow *, const char *) = dlsym(RTLD_NEXT, "glfwSetWindowTitle");
  if (window == viewer) title = "MuJoCo | Yellow cross: place target (0.45, 0.25, 0.02 m)";
  set_title(window, title);
}

#include <mujoco/mujoco.h>

void mjr_render(mjrRect viewport, mjvScene *scene, const mjrContext *context) {
  void (*render)(mjrRect, mjvScene *, const mjrContext *) = dlsym(RTLD_NEXT, "mjr_render");
  const int original_count = scene->ngeom;
  if (viewer && glfwGetCurrentContext() == viewer && scene->maxgeom - original_count >= 3) {
    const mjtNum center[] = {0.45, 0.25, 0.006};
    const mjtNum x_arm[] = {0.065, 0.006, 0.002};
    const mjtNum y_arm[] = {0.006, 0.065, 0.002};
    const mjtNum ring[] = {0.038, 0.038, 0.001};
    const mjtNum identity[] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const float yellow[] = {1.0f, 0.85f, 0.02f, 1.0f};
    const float dark[] = {0.12f, 0.09f, 0.01f, 1.0f};
    mjv_initGeom(&scene->geoms[scene->ngeom++], mjGEOM_ELLIPSOID, ring, center, identity, dark);
    mjv_initGeom(&scene->geoms[scene->ngeom++], mjGEOM_BOX, x_arm, center, identity, yellow);
    mjv_initGeom(&scene->geoms[scene->ngeom++], mjGEOM_BOX, y_arm, center, identity, yellow);
  }
  render(viewport, scene, context);
  scene->ngeom = original_count;
}
