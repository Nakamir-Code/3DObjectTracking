// SPDX-License-Identifier: MIT
#pragma once

typedef unsigned int GLuint;
typedef int GLint;
typedef unsigned int GLenum;
typedef float GLfloat;
typedef unsigned char GLboolean;
typedef int GLsizei;

#define GL_TRUE 1
#define GL_FALSE 0
#define GLEW_OK 0

inline GLenum glewInit() { return 1; }
