#pragma once

// Include the Core Profile declarations before any platform GL header.
#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION
#define GLFW_INCLUDE_GLCOREARB
#else
#define GL_GLEXT_PROTOTYPES
#endif
#include <GLFW/glfw3.h>
