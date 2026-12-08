// Aerobot-Z OpenGL + Bullet Physics Demo (Final: Movement + Animation)
#define GLM_ENABLE_EXPERIMENTAL

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <bullet/btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdlib> // For rand, srand

#include <ctime> // For time
#include <fstream>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/transform.hpp>
#include <iostream>
#include <map>
#include <string>
#include <vector>

// Cubic Bezier Interpolation
glm::vec3 cubicBezier(glm::vec3 p0, glm::vec3 p1, glm::vec3 p2, glm::vec3 p3,
                      float t) {
  float u = 1.0f - t;
  float tt = t * t;
  float uu = u * u;
  float uuu = uu * u;
  float ttt = tt * t;

  glm::vec3 p = (uuu * p0); // (1-t)^3 * P0
  p += (3 * uu * t * p1);   // 3 * (1-t)^2 * t * P1
  p += (3 * u * tt * p2);   // 3 * (1-t) * t^2 * P2
  p += (ttt * p3);          // t^3 * P3

  return p;
}

#define GLUT_DISABLE_ATEXIT_HACK
#include <GL/glut.h> // [HUD] GLUT for Bitmap Fonts

// [HUD] Screen Dimensions (for Ortho2D)
const unsigned int SCR_WIDTH = 1200;
const unsigned int SCR_HEIGHT = 800;

// Relative path from build/Release/ executable to project root
const std::string MESH_BASE_PATH = "../../my_bullet-master/data/a1/meshes/";

const int ARM_1_INDEX = 0;
const int ARM_2_INDEX = 1;
bool yawActive[2] = {false, false}; // Is typing yaw
float yawHoldVal[2] = {0.0f, 0.0f}; // Yaw angle to hold when no input
bool isPaused = false;
bool lastPState = false;
btRigidBody *gLiftBody = nullptr;
btGeneric6DofConstraint *gLiftConstraint = nullptr;

struct Camera {
  glm::vec3 Position;
  glm::vec3 Front;
  glm::vec3 Up;
  glm::vec3 Right;
  glm::vec3 WorldUp;
  float Yaw;
  float Pitch;
  float MovementSpeed;
  float MouseSensitivity;
  Camera(glm::vec3 position = glm::vec3(0.0f, 0.6f, 2.0f),
         glm::vec3 up = glm::vec3(0.0f, 1.0f, 0.0f))
      : Front(glm::vec3(0.0f, 0.0f, -1.0f)), MovementSpeed(2.5f),
        MouseSensitivity(0.1f), Yaw(-135.0f), Pitch(-25.0f) {
    Position = position;
    WorldUp = up;
    updateCameraVectors();
  }
  glm::mat4 GetViewMatrix() {
    return glm::lookAt(Position, Position + Front, Up);
  }
  void ProcessKeyboard(int direction, float deltaTime) {
    float velocity = MovementSpeed * deltaTime;
    if (direction == 0)
      Position += Front * velocity;
    if (direction == 1)
      Position -= Front * velocity;
    if (direction == 2)
      Position -= Right * velocity;
    if (direction == 3)
      Position += Right * velocity;
    if (direction == 4)
      Position += WorldUp * velocity;
    if (direction == 5)
      Position -= WorldUp * velocity;
  }
  void ProcessMouseMovement(float xoffset, float yoffset,
                            bool constrainPitch = true) {

    xoffset *= MouseSensitivity;
    yoffset *= MouseSensitivity;
    Yaw += xoffset;
    Pitch += yoffset;
    if (constrainPitch) {
      if (Pitch > 89.0f)
        Pitch = 89.0f;
      if (Pitch < -89.0f)
        Pitch = -89.0f;
    }
    updateCameraVectors();
  }

private:
  void updateCameraVectors() {
    glm::vec3 front;
    front.x = cos(glm::radians(Yaw)) * cos(glm::radians(Pitch));
    front.y = sin(glm::radians(Pitch));
    front.z = sin(glm::radians(Yaw)) * cos(glm::radians(Pitch));
    Front = glm::normalize(front);
    Right = glm::normalize(glm::cross(Front, WorldUp));
    Up = glm::normalize(glm::cross(Right, Front));
  }
};

Camera camera(glm::vec3(1.5f, 2.0f, 1.5f)); // Higher Initial Position
// 【中文提示】如果老师问：“能不能改变初始视角？”或者“初始位置在哪里？”
// [English Hint] "Can you change the initial camera view?" or "Where is the
// start position?" 请修改上面的 glm::vec3(1.5f, 0.8f, 1.5f)。 格式是 (X, Y,
// Z)。Y是高度。 例如：改成 (3.0f, 2.0f, 3.0f) 可以让视角更远、更高。
bool firstMouse = true;
float lastX = 600, lastY = 400;
float deltaTime = 0.0f;
float lastFrame = 0.0f;

// Light Control
bool isLightOn = true;
bool lastBState = false;

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

// Texture Globals
GLuint textureWood = 0;

// Cinematic Camera (Bezier)
bool bezierActive = false;
float bezierTime = 0.0f;
glm::vec3 bP0, bP1, bP2, bP3;
bool lastVState = false;

struct JointControl {
  btHingeConstraint *hinge;
  std::string name;
  float targetAngle;
  float kp, kd;
  float maxMotorImpulse;
  int legIndex; // -1 for Arm
  int armIndex; // 0 or 1
};

std::vector<JointControl> robotJoints;
btRigidBody *gTrunkBody = nullptr; // Global handle to Move
btRigidBody *gCrateBody =
    nullptr; // Global Current Target (Deprecated in favor of list)
std::vector<btRigidBody *> gCrates;                   // All Crates
std::vector<btRigidBody *> gWristBodies;              // Global Wrists
btPoint2PointConstraint *gMagnetConstraint = nullptr; // Global Magnet

// Texture Loader
GLuint loadTexture(const char *path) {
  GLuint textureID;
  glGenTextures(1, &textureID);

  int width, height, nrComponents;
  // stbi_set_flip_vertically_on_load(true); // OpenGL expects Y up

  // [FIX] Force loading as 3 channels (RGB).
  // If we let it auto-detect, grayscale images (1 channel) load as GL_RED,
  // which makes the floor look pure RED in the shader.
  // By forcing 3, stb_image converts Grayscale -> RGB (r,r,r).
  unsigned char *data = stbi_load(path, &width, &height, &nrComponents, 3);

  if (data) {
    GLenum format = GL_RGB;
    // nrComponents is irrelevant for format now, as we forced 3.

    glBindTexture(GL_TEXTURE_2D, textureID);
    glTexImage2D(GL_TEXTURE_2D, 0, format, width, height, 0, format,
                 GL_UNSIGNED_BYTE, data);
    glGenerateMipmap(GL_TEXTURE_2D);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    stbi_image_free(data);
    std::cout << "Texture Loaded (Forced RGB): " << path << std::endl;
  } else {
    std::cout << "Texture failed to load at path: " << path << std::endl;
    stbi_image_free(data);
  }

  return textureID;
}

bool loadSTL(const std::string &filename, std::vector<glm::vec3> &vertices,
             std::vector<glm::vec3> &normals) {
  std::ifstream file(filename, std::ios::binary);
  if (!file)
    return false;
  char header[80];
  file.read(header, 80);
  uint32_t triangleCount;
  file.read(reinterpret_cast<char *>(&triangleCount), 4);
  for (uint32_t i = 0; i < triangleCount; ++i) {
    float normal[3], v1[3], v2[3], v3[3];
    uint16_t attr;
    file.read(reinterpret_cast<char *>(normal), 12);
    file.read(reinterpret_cast<char *>(v1), 12);
    file.read(reinterpret_cast<char *>(v2), 12);
    file.read(reinterpret_cast<char *>(v3), 12);
    file.read(reinterpret_cast<char *>(&attr), 2);
    glm::vec3 n(normal[0], normal[1], normal[2]);
    vertices.push_back(glm::vec3(v1[0], v1[1], v1[2]));
    vertices.push_back(glm::vec3(v2[0], v2[1], v2[2]));
    vertices.push_back(glm::vec3(v3[0], v3[1], v3[2]));
    normals.push_back(n);
    normals.push_back(n);
    normals.push_back(n);
  }
  return true;
}

class Shader {
public:
  GLuint program;
  void loadFromString(const char *vs, const char *fs) {
    GLuint v = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(v, 1, &vs, NULL);
    glCompileShader(v);
    checkCompileErrors(v, "VERTEX");
    GLuint f = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(f, 1, &fs, NULL);
    glCompileShader(f);
    checkCompileErrors(f, "FRAGMENT");
    program = glCreateProgram();
    glAttachShader(program, v);
    glAttachShader(program, f);
    glLinkProgram(program);
    checkCompileErrors(program, "PROGRAM");
    glDeleteShader(v);
    glDeleteShader(f);
  }
  void use() { glUseProgram(program); }

private:
  void checkCompileErrors(GLuint shader, std::string type) {
    GLint success;
    GLchar infoLog[1024];
    if (type != "PROGRAM") {
      glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
      if (!success) {
        glGetShaderInfoLog(shader, 1024, NULL, infoLog);
        std::cout
            << "| ERROR::SHADER-COMPILATION-ERROR of type: " << type << "|\n"
            << infoLog
            << "\n -- --------------------------------------------------- -- "
            << std::endl;
      }

    } else {
      glGetProgramiv(shader, GL_LINK_STATUS, &success);
      if (!success) {
        glGetProgramInfoLog(shader, 1024, NULL, infoLog);
        std::cout
            << "| ERROR::PROGRAM-LINKING-ERROR of type: " << type << "|\n"
            << infoLog
            << "\n -- --------------------------------------------------- -- "
            << std::endl;
      }
    }
  }
};

class RobotLink {
public:
  btRigidBody *body;
  glm::vec3 color;
  std::vector<glm::vec3> vertices;
  std::vector<glm::vec3> normals;
  GLuint vao, vbo;
  glm::mat4 visualOffset;
  glm::mat4 visualRotation;
  glm::mat4 coordCorrection;
  std::string visualType; // For handling GLUT primitives
  glm::vec3 visualScale;  // Scale/Dimensions for GLUT primitives
  RobotLink(btRigidBody *b, const glm::vec3 &c)
      : body(b), color(c), visualOffset(1.0f), visualRotation(1.0f),
        visualType("mesh"), visualScale(1.0f) {
    coordCorrection =
        glm::rotate(glm::mat4(1.0f), glm::radians(-90.0f), glm::vec3(1, 0, 0));
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
  }
  ~RobotLink() {
    glDeleteVertexArrays(1, &vao);
    glDeleteBuffers(1, &vbo);
  }
  void loadMesh(const std::string &filename) {
    if (!loadSTL(filename, vertices, normals)) {
      createBoxShape(0.05f, 0.05f, 0.05f);
      return;
    }
    setupMesh();
  }
  void createBoxShape(float sx, float sy, float sz) {
    vertices = {
        {-sx, -sy, sz}, {sx, -sy, sz},  {sx, sy, sz},    {sx, sy, sz},
        {-sx, sy, sz},  {-sx, -sy, sz}, {-sx, -sy, -sz}, {-sx, sy, -sz},
        {sx, sy, -sz},  {sx, sy, -sz},  {sx, -sy, -sz},  {-sx, -sy, -sz},
        {-sx, sy, -sz}, {-sx, sy, sz},  {sx, sy, sz},    {sx, sy, sz},
        {sx, sy, -sz},  {-sx, sy, -sz}, {-sx, -sy, -sz}, {sx, -sy, -sz},
        {sx, -sy, sz},  {sx, -sy, sz},  {-sx, -sy, sz},  {-sx, -sy, -sz},
        {sx, -sy, -sz}, {sx, sy, -sz},  {sx, sy, sz},    {sx, sy, sz},
        {sx, -sy, sz},  {sx, -sy, -sz}, {-sx, -sy, -sz}, {-sx, -sy, sz},
        {-sx, sy, sz},  {-sx, sy, sz},  {-sx, sy, -sz},  {-sx, -sy, -sz}};
    for (size_t i = 0; i < vertices.size(); i += 6) {
      glm::vec3 n = glm::normalize(glm::cross(vertices[i + 1] - vertices[i],
                                              vertices[i + 2] - vertices[i]));
      for (int k = 0; k < 6; ++k)
        normals.push_back(n);
    }
    coordCorrection = glm::mat4(1.0f);
    setupMesh();
  }

  void createCylinderShape(float radius, float width, int segments = 32) {
    vertices.clear();
    normals.clear();
    float halfWidth = width * 0.5f;
    float thetaStep = 6.2831853f / segments;

    // Ends (Circles)
    for (int s = 0; s < 2; ++s) { // 0=Front(+Z), 1=Back(-Z)
      float z = (s == 0 ? halfWidth : -halfWidth);
      glm::vec3 normal(0, 0, (s == 0 ? 1 : -1));

      // Center vertex
      glm::vec3 center(0, 0, z);

      for (int i = 0; i < segments; ++i) {
        float t1 = i * thetaStep;
        float t2 = (i + 1) * thetaStep;

        glm::vec3 v1(radius * cos(t1), radius * sin(t1), z);
        glm::vec3 v2(radius * cos(t2), radius * sin(t2), z);

        // Triangle fan
        if (s == 0) { // Front: CCW
          vertices.push_back(center);
          vertices.push_back(v2);
          vertices.push_back(v1);

        } else { // Back: CW (to face out)
          vertices.push_back(center);
          vertices.push_back(v1);
          vertices.push_back(v2);
        }
        normals.push_back(normal);
        normals.push_back(normal);
        normals.push_back(normal);
      }
    }

    // Side (Quads)
    for (int i = 0; i < segments; ++i) {
      float t1 = i * thetaStep;
      float t2 = (i + 1) * thetaStep;

      glm::vec3 n1(cos(t1), sin(t1), 0);
      glm::vec3 n2(cos(t2), sin(t2), 0);

      glm::vec3 v1(radius * cos(t1), radius * sin(t1), halfWidth);
      glm::vec3 v2(radius * cos(t2), radius * sin(t2), halfWidth);
      glm::vec3 v3(radius * cos(t2), radius * sin(t2), -halfWidth);
      glm::vec3 v4(radius * cos(t1), radius * sin(t1), -halfWidth);

      // Tri 1
      vertices.push_back(v1);
      vertices.push_back(v2);
      vertices.push_back(v3);
      normals.push_back(n1);
      normals.push_back(n2);
      normals.push_back(n2);
      // Tri 2
      vertices.push_back(v1);
      vertices.push_back(v3);
      vertices.push_back(v4);
      normals.push_back(n1);
      normals.push_back(n2);
      normals.push_back(n1);
    }

    // No rotation needed if Z is axis
    coordCorrection = glm::mat4(1.0f);
    setupMesh();
  }

  // Append a Box Shape to the existing mesh (for Compound Visuals)
  void appendBoxShape(const glm::vec3 &offset, const glm::vec3 &halfExtents,
                      const glm::vec3 &colorVal) {
    float sx = halfExtents.x;
    float sy = halfExtents.y;
    float sz = halfExtents.z;

    // Local Vertices for a box
    std::vector<glm::vec3> boxVerts = {
        {-sx, -sy, sz}, {sx, -sy, sz},  {sx, sy, sz},    {sx, sy, sz},
        {-sx, sy, sz},  {-sx, -sy, sz}, {-sx, -sy, -sz}, {-sx, sy, -sz},
        {sx, sy, -sz},  {sx, sy, -sz},  {sx, -sy, -sz},  {-sx, -sy, -sz},
        {-sx, sy, -sz}, {-sx, sy, sz},  {sx, sy, sz},    {sx, sy, sz},
        {sx, sy, -sz},  {-sx, sy, -sz}, {-sx, -sy, -sz}, {sx, -sy, -sz},
        {sx, -sy, sz},  {sx, -sy, sz},  {-sx, -sy, sz},  {-sx, -sy, -sz},
        {sx, -sy, -sz}, {sx, sy, -sz},  {sx, sy, sz},    {sx, sy, sz},
        {sx, -sy, sz},  {sx, -sy, -sz}, {-sx, -sy, -sz}, {-sx, -sy, sz},
        {-sx, sy, sz},  {-sx, sy, sz},  {-sx, sy, -sz},  {-sx, -sy, -sz}};

    // Calculate Normals
    std::vector<glm::vec3> boxNorms;
    for (size_t i = 0; i < boxVerts.size(); i += 6) {
      glm::vec3 n = glm::normalize(glm::cross(boxVerts[i + 1] - boxVerts[i],
                                              boxVerts[i + 2] - boxVerts[i]));
      for (int k = 0; k < 6; ++k)
        boxNorms.push_back(n);
    }

    // Append with Offset
    for (size_t i = 0; i < boxVerts.size(); ++i) {
      vertices.push_back(boxVerts[i] + offset);
      normals.push_back(boxNorms[i]);
    }
    // Note: We don't call setupMesh() here, expected to be called after all
    // appends. But we must call it eventually.
    setupMesh();
  }

  // Append a Cylinder Shape (Z-Axis Aligned)
  void appendCylinderShape(const glm::vec3 &offset, float radius, float width,
                           const glm::vec3 &colorVal) {
    float halfWidth = width * 0.5f;
    int segments = 32;
    float thetaStep = 6.2831853f / segments;

    std::vector<glm::vec3> cylVerts;
    std::vector<glm::vec3> cylNorms;

    // Ends
    for (int s = 0; s < 2; ++s) {
      float z = (s == 0 ? halfWidth : -halfWidth);
      glm::vec3 normal(0, 0, (s == 0 ? 1 : -1));
      glm::vec3 center(0, 0, z);

      for (int i = 0; i < segments; ++i) {
        float t1 = i * thetaStep;
        float t2 = (i + 1) * thetaStep;
        glm::vec3 v1(radius * cos(t1), radius * sin(t1), z);
        glm::vec3 v2(radius * cos(t2), radius * sin(t2), z);

        if (s == 0) {
          cylVerts.push_back(center);
          cylVerts.push_back(v2);
          cylVerts.push_back(v1);

        } else {
          cylVerts.push_back(center);
          cylVerts.push_back(v1);
          cylVerts.push_back(v2);
        }
        cylNorms.push_back(normal);
        cylNorms.push_back(normal);
        cylNorms.push_back(normal);
      }
    }

    // Sides
    for (int i = 0; i < segments; ++i) {
      float t1 = i * thetaStep;
      float t2 = (i + 1) * thetaStep;
      glm::vec3 n1(cos(t1), sin(t1), 0);
      glm::vec3 n2(cos(t2), sin(t2), 0);
      glm::vec3 v1(radius * cos(t1), radius * sin(t1), halfWidth);
      glm::vec3 v2(radius * cos(t2), radius * sin(t2), halfWidth);
      glm::vec3 v3(radius * cos(t2), radius * sin(t2), -halfWidth);
      glm::vec3 v4(radius * cos(t1), radius * sin(t1), -halfWidth);

      cylVerts.push_back(v1);
      cylVerts.push_back(v2);
      cylVerts.push_back(v3);
      cylNorms.push_back(n1);
      cylNorms.push_back(n2);
      cylNorms.push_back(n2);

      cylVerts.push_back(v1);
      cylVerts.push_back(v3);
      cylVerts.push_back(v4);
      cylNorms.push_back(n1);
      cylNorms.push_back(n2);
      cylNorms.push_back(n1);
    }

    for (size_t i = 0; i < cylVerts.size(); ++i) {
      vertices.push_back(cylVerts[i] + offset);
      normals.push_back(cylNorms[i]);
    }
    setupMesh();
  }

  // Append a Sphere Shape (UV Sphere)
  void appendSphereShape(const glm::vec3 &offset, float radius,
                         const glm::vec3 &colorVal, int segments = 16,
                         int rings = 16) {
    std::vector<glm::vec3> sphereVerts;
    std::vector<glm::vec3> sphereNorms;

    for (int r = 0; r < rings; ++r) {
      for (int s = 0; s < segments; ++s) {
        float phi1 = 3.14159f * (float)r / rings;
        float phi2 = 3.14159f * (float)(r + 1) / rings;
        float theta1 = 2.0f * 3.14159f * (float)s / segments;
        float theta2 = 2.0f * 3.14159f * (float)(s + 1) / segments;

        glm::vec3 v1(radius * sin(phi1) * cos(theta1), radius * cos(phi1),
                     radius * sin(phi1) * sin(theta1));
        glm::vec3 v2(radius * sin(phi1) * cos(theta2), radius * cos(phi1),
                     radius * sin(phi1) * sin(theta2));
        glm::vec3 v3(radius * sin(phi2) * cos(theta2), radius * cos(phi2),
                     radius * sin(phi2) * sin(theta2));
        glm::vec3 v4(radius * sin(phi2) * cos(theta1), radius * cos(phi2),
                     radius * sin(phi2) * sin(theta1));

        glm::vec3 n1 = glm::normalize(v1);
        glm::vec3 n2 = glm::normalize(v2);
        glm::vec3 n3 = glm::normalize(v3);
        glm::vec3 n4 = glm::normalize(v4);

        // Triangle 1
        sphereVerts.push_back(v1);
        sphereVerts.push_back(v2);
        sphereVerts.push_back(v3);
        sphereNorms.push_back(n1);
        sphereNorms.push_back(n2);
        sphereNorms.push_back(n3);

        // Triangle 2
        sphereVerts.push_back(v1);
        sphereVerts.push_back(v3);
        sphereVerts.push_back(v4);
        sphereNorms.push_back(n1);
        sphereNorms.push_back(n3);
        sphereNorms.push_back(n4);
      }
    }

    for (size_t i = 0; i < sphereVerts.size(); ++i) {
      vertices.push_back(sphereVerts[i] + offset);
      normals.push_back(sphereNorms[i]);
    }
    setupMesh();
  }

private:
  void setupMesh() {
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    std::vector<float> data;
    for (size_t i = 0; i < vertices.size(); ++i) {
      data.push_back(vertices[i].x);
      data.push_back(vertices[i].y);
      data.push_back(vertices[i].z);
      if (i < normals.size()) {
        data.push_back(normals[i].x);
        data.push_back(normals[i].y);
        data.push_back(normals[i].z);

      } else {
        data.push_back(0);
        data.push_back(1);
        data.push_back(0);
      }
    }
    glBufferData(GL_ARRAY_BUFFER, data.size() * sizeof(float), data.data(),
                 GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);
  }
};

GLFWwindow *window;
Shader *shader;
btDiscreteDynamicsWorld *dynamicsWorld;
std::vector<RobotLink *> robotLinks;
RobotLink *unitCubeVisual = nullptr;
glm::mat4 projection, view;
GLuint groundVAO, groundVBO;

void initGround() {
  float size = 50.0f;
  float y = 0.0f;
  float uvMult = 10.0f; // Tile the texture 10 times

  // Format: Pos(3), Normal(3), Tex(2)
  std::vector<float> data = {
      // Quad 1
      -size, y, size, 0, 1, 0, 0.0f, 0.0f,     // Top-Left
      size, y, size, 0, 1, 0, uvMult, 0.0f,    // Top-Right
      size, y, -size, 0, 1, 0, uvMult, uvMult, // Bottom-Right

      // Quad 2
      size, y, -size, 0, 1, 0, uvMult, uvMult, // Bottom-Right
      -size, y, -size, 0, 1, 0, 0.0f, uvMult,  // Bottom-Left
      -size, y, size, 0, 1, 0, 0.0f, 0.0f      // Top-Left
  };

  glGenVertexArrays(1, &groundVAO);
  glGenBuffers(1, &groundVBO);
  glBindVertexArray(groundVAO);
  glBindBuffer(GL_ARRAY_BUFFER, groundVBO);
  glBufferData(GL_ARRAY_BUFFER, data.size() * sizeof(float), data.data(),
               GL_STATIC_DRAW);

  // Pos
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void *)0);
  glEnableVertexAttribArray(0);

  // Normal
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float),
                        (void *)(3 * sizeof(float)));
  glEnableVertexAttribArray(1);

  // Tex
  glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float),
                        (void *)(6 * sizeof(float)));
  glEnableVertexAttribArray(2);
}

void mouse_callback(GLFWwindow *window, double xpos, double ypos) {
  if (firstMouse) {
    lastX = (float)xpos;
    lastY = (float)ypos;
    firstMouse = false;
  }

  float xoffset = (float)(xpos - lastX);
  float yoffset = (float)(lastY - ypos);
  lastX = (float)xpos;
  lastY = (float)ypos;

  camera.ProcessMouseMovement(xoffset, yoffset);
}

// === ROBOT CONTROL VARS ===
float robotSpeed = 0.0f;
float robotTurn = 0.0f;

float walkTime = 0.0f; // For animation

// PHYSICS CONTROL VARS
float currentRobotSpeed = 0.0f;
float currentRobotTurn = 0.0f;
float accel = 2.0f;
// 【中文提示】如果老师问：“机器人能不能跑得更快？”
// [English Hint] "Can you make the robot run faster?"
// 请修改上面的 accel = 2.0f; (加速度)
// 或者修改下面的 clamp 限制 (currentRobotSpeed > 1.0f 中的 1.0f)

// Speed increases by this per second
float friction = 3.0f; // Speed decreases by this when idle

// === ARM CONTROL VARS ===
// Dual Arm Support
// Index 0: Lift Arm
// Index 1: Body Arm
int activeArm = 0; // Control signals - initialized to "Parked" state
float armShoulderPitchVal[] = {-0.6f, -0.6f}; // Lifted Up
float armShoulderYawVal[] = {0.0f, 0.0f};
float armElbowPitchVal[] = {0.8f, 0.8f}; // Folded In
float armElbowRollVal[2] = {0.0f, 0.0f}; // Elbow Roll
float armWristRollVal[2] = {0.0f, 0.0f};
float armWristPitchVal[2] = {0.0f, 0.0f}; // Wrist Pitch
bool gripperClosed[2] = {false, false};

bool lastSpaceState = false;
bool lastTabState = false; // Toggle arm
bool lastCState = false;   // Reset Grippers

// Lifting Platform
btGeneric6DofConstraint *lift6dof = nullptr;
float liftTargetPos = 0.0f; // 0 (Down) to 1.0 (Up)

// Rail Slider for Arm B
btSliderConstraint *railSlider = nullptr;
float railTargetPos = 0.0f;

// Rail Extensions
bool railExtState = false; // False = Retracted, True = Extended
btSliderConstraint *railExtL = nullptr;
btSliderConstraint *railExtR = nullptr;

void handleUserControls(GLFWwindow *window) {
  if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
    glfwSetWindowShouldClose(window, true);

  // --- CAMERA CONTROLS (WASD + QE) ---
  if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
    camera.ProcessKeyboard(0, deltaTime);
  if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
    camera.ProcessKeyboard(1, deltaTime);
  if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
    camera.ProcessKeyboard(2, deltaTime);
  if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
    camera.ProcessKeyboard(3, deltaTime);
  if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS)
    camera.ProcessKeyboard(4, deltaTime);
  if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS)
    camera.ProcessKeyboard(5, deltaTime);

  // --- PAUSE SYSTEM ---
  bool pState = glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS;
  if (pState && !lastPState) {
    isPaused = !isPaused;
    if (isPaused) {
      glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    } else {
      glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
    }
  }
  lastPState = pState;

  // --- LIGHT CONTROL ---
  bool bState = glfwGetKey(window, GLFW_KEY_B) == GLFW_PRESS;
  if (bState && !lastBState) {
    isLightOn = !isLightOn;
    std::cout << "Light Toggled: " << (isLightOn ? "ON" : "OFF") << std::endl;
  }
  lastBState = bState;

  // --- CINEMATIC FLYOVER (BEZIER) ---
  bool vState = glfwGetKey(window, GLFW_KEY_V) == GLFW_PRESS;
  if (vState && !lastVState && !bezierActive) {
    bezierActive = true;
    bezierTime = 0.0f;

    // Control Points
    bP0 = camera.Position;
    bP3 = glm::vec3(4.0f, 4.0f, 4.0f);
    // 【中文提示】如果老师问：“能不能改变飞行的终点？”或者“飞行轨迹是怎么控制的？”
    // [English Hint] "Can you change the flight destination?" or "How is the
    // path controlled?" 修改上面的 bP3 (终点) 或者下面的 bP1/bP2
    // (控制点/弯曲程度)。 bP3 是终点坐标。 bP1
    // 是起点的控制杆顶点（影响起飞方向）。 bP2
    // 是终点的控制杆顶点（影响降落方向）。

    // Curve Control Points (Arc Upwards)
    bP1 = bP0 + glm::vec3(0.0f, 4.0f, 0.0f); // Up from start
    bP2 = bP3 + glm::vec3(0.0f, 4.0f, 0.0f); // Up from end

    std::cout << "Cinematic Flyover Triggered!" << std::endl;
  }
  lastVState = vState;

  if (isPaused || bezierActive) // Disable robot control if paused OR flying
    return;                     // Stop processing Robot inputs

  // --- ROBOT CONTROLS (ARROW KEYS ONLY) ---
  bool up = glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS;
  bool down = glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS;
  bool left = glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS;
  bool right = glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS;

  // Forward/Backward
  if (up) {
    currentRobotSpeed += accel * deltaTime;

  } else if (down) {
    currentRobotSpeed -= accel * deltaTime;

  } else {
    // Natural Friction (Drag)
    if (currentRobotSpeed > 0) {
      currentRobotSpeed -= friction * deltaTime;
      if (currentRobotSpeed < 0)
        currentRobotSpeed = 0;

    } else if (currentRobotSpeed < 0) {
      currentRobotSpeed += friction * deltaTime;
      if (currentRobotSpeed > 0)
        currentRobotSpeed = 0;
    }
  }
  // Clamp Speed (-1 to 1)
  if (currentRobotSpeed > 1.0f)
    currentRobotSpeed = 1.0f;
  if (currentRobotSpeed < -1.0f)
    currentRobotSpeed = -1.0f;

  // Left/Right
  if (left) {
    currentRobotTurn += accel * deltaTime;

  } else if (right) {
    currentRobotTurn -= accel * deltaTime;

  } else {
    // Friction
    if (currentRobotTurn > 0) {
      currentRobotTurn -= friction * deltaTime;
      if (currentRobotTurn < 0)
        currentRobotTurn = 0;

    } else if (currentRobotTurn < 0) {
      currentRobotTurn += friction * deltaTime;
      if (currentRobotTurn > 0)
        currentRobotTurn = 0;
    }
  }
  // Clamp Turn (-1 to 1)
  if (currentRobotTurn > 1.0f)
    currentRobotTurn = 1.0f;
  if (currentRobotTurn < -1.0f)
    currentRobotTurn = -1.0f;

  // Assign to global control vars
  robotSpeed = currentRobotSpeed;
  robotTurn = currentRobotTurn;

  // --- ARM CONTROLS ---
  // TAB: Toggle Active Arm
  bool tab = glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS;
  if (tab && !lastTabState) {
    activeArm = (activeArm + 1) % 2;
    std::cout << "Switched to Arm: " << (activeArm + 1) << std::endl;
  }
  lastTabState = tab;

  // Gripper (Spacebar Toggle for Active Arm)
  bool space = glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS;
  if (space && !lastSpaceState) {
    gripperClosed[activeArm] = !gripperClosed[activeArm];
    std::cout << "Gripper " << activeArm << ": "
              << (gripperClosed[activeArm] ? "Closed" : "Open") << std::endl;
  }
  lastSpaceState = space;

  // RESET GRIPPERS (Key C)
  bool cState = glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS;
  if (cState && !lastCState) {
    gripperClosed[0] = false;
    gripperClosed[1] = false;
    std::cout << "All Grippers Reset (OPEN)" << std::endl;
    // Force release any magnet constraint
    if (gMagnetConstraint) {
      dynamicsWorld->removeConstraint(gMagnetConstraint);
      delete gMagnetConstraint;
      gMagnetConstraint = nullptr;
    }
  }
  lastCState = cState;

  // I/K: Shoulder Pitch
  if (glfwGetKey(window, GLFW_KEY_I) == GLFW_PRESS)
    armShoulderPitchVal[activeArm] += deltaTime * 2.0f;
  if (glfwGetKey(window, GLFW_KEY_K) == GLFW_PRESS)
    armShoulderPitchVal[activeArm] -= deltaTime * 2.0f;

  // J/L: Shoulder Yaw
  yawActive[activeArm] = false;

  if (glfwGetKey(window, GLFW_KEY_J) == GLFW_PRESS) {
    armShoulderYawVal[activeArm] += deltaTime * 2.0f;
    yawActive[activeArm] = true;
  } else if (glfwGetKey(window, GLFW_KEY_L) == GLFW_PRESS) {
    armShoulderYawVal[activeArm] -= deltaTime * 2.0f;
    yawActive[activeArm] = true;
  }

  // 当刚刚从“有输入”变为“无输入”时，锁定保持角
  if (!yawActive[activeArm]) {
    yawHoldVal[activeArm] = armShoulderYawVal[activeArm];
  }

  // T/G: Elbow Roll [NEW]
  if (glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS)
    armElbowRollVal[activeArm] += deltaTime * 2.0f;
  if (glfwGetKey(window, GLFW_KEY_G) == GLFW_PRESS)
    armElbowRollVal[activeArm] -= deltaTime * 2.0f;

  // U/O: Elbow Pitch
  if (glfwGetKey(window, GLFW_KEY_U) == GLFW_PRESS)
    armElbowPitchVal[activeArm] += deltaTime * 2.0f;
  if (glfwGetKey(window, GLFW_KEY_O) == GLFW_PRESS)
    armElbowPitchVal[activeArm] -= deltaTime * 2.0f;

  // Y/H: Wrist Pitch [NEW]
  if (glfwGetKey(window, GLFW_KEY_Y) == GLFW_PRESS)
    armWristPitchVal[activeArm] += deltaTime * 2.0f;
  if (glfwGetKey(window, GLFW_KEY_H) == GLFW_PRESS)
    armWristPitchVal[activeArm] -= deltaTime * 2.0f;

  // N/M: Wrist Roll
  if (glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS)
    armWristRollVal[activeArm] += deltaTime * 2.0f;
  if (glfwGetKey(window, GLFW_KEY_M) == GLFW_PRESS)
    armWristRollVal[activeArm] -= deltaTime * 2.0f;

  // --- LIFT CONTROLS (R / F) ---
  if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS)
    liftTargetPos += deltaTime * 0.6f;

  if (glfwGetKey(window, GLFW_KEY_F) == GLFW_PRESS)
    liftTargetPos -= deltaTime * 0.6f;

  // Clamp Lift Range
  if (liftTargetPos > 1.6f)
    liftTargetPos = 1.6f;
  if (liftTargetPos < 0.0f)
    liftTargetPos = 0.0f;

  // --- RAIL CONTROL (Extensions = / -) ---
  if (glfwGetKey(window, GLFW_KEY_EQUAL) == GLFW_PRESS)
    railExtState = true;
  if (glfwGetKey(window, GLFW_KEY_MINUS) == GLFW_PRESS)
    railExtState = false;

  // --- RAIL CONTROL ([ / ]) ---
  // [: Retract (Left)
  if (glfwGetKey(window, GLFW_KEY_LEFT_BRACKET) == GLFW_PRESS)
    railTargetPos -= deltaTime * 0.5f;
  // ]: Extend (Right)
  if (glfwGetKey(window, GLFW_KEY_RIGHT_BRACKET) == GLFW_PRESS)
    railTargetPos += deltaTime * 0.5f;

  // Clamp Rail
  float limit = railExtState ? 1.2f : 0.6f;
  if (railTargetPos > limit)
    railTargetPos = limit;
  if (railTargetPos < -limit)
    railTargetPos = -limit;
}

bool initializeGraphicsEngine() {
  if (!glfwInit())
    return false;
  window = glfwCreateWindow(
      1200, 800, "AEROBOT-Z Platform (TAB: Arm, SPACE: Grip, R/F: Lift)",
      NULL, NULL);
  if (!window) {
    glfwTerminate();
    return false;
  }
  glfwMakeContextCurrent(window);
  glfwSetCursorPosCallback(window, mouse_callback);
  glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
  glewExperimental = GL_TRUE;
  if (glewInit() != GLEW_OK)
    return false;
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);

  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(1.0f, 1.0f);

  glShadeModel(GL_SMOOTH);

  glClearColor(0.05f, 0.05f, 0.08f, 1.0f); // Deep Space Visual
  projection =
      glm::perspective(glm::radians(45.0f), 1200.0f / 800.0f, 0.1f, 100.0f);
  initGround();
  // Init Unit Cube for visual scaling
  unitCubeVisual = new RobotLink(nullptr, glm::vec3(1));
  unitCubeVisual->createBoxShape(0.5f, 0.5f,
                                 0.5f); // Half-extents 0.5 -> Size 1.0
  return true;
}

void setupPhysicsWorld() {
  btDefaultCollisionConfiguration *cc = new btDefaultCollisionConfiguration();
  btCollisionDispatcher *disp = new btCollisionDispatcher(cc);
  btBroadphaseInterface *bp = new btDbvtBroadphase();
  btSequentialImpulseConstraintSolver *sol =
      new btSequentialImpulseConstraintSolver;
  dynamicsWorld = new btDiscreteDynamicsWorld(disp, bp, sol, cc);
  dynamicsWorld->setGravity(btVector3(0, -9.8, 0));
  // 【中文提示】如果老师问：“能不能改变重力？比如模拟月球重力？”
  // [English Hint] "Can you change the gravity?" (e.g. Moon gravity)
  // 请修改上面的 -9.8。
  // 月球重力大约是 -1.6。
  // 零重力是 0。
  // Increase solver iterations for rock-solid stability
  dynamicsWorld->getSolverInfo().m_numIterations = 100;

  btCollisionShape *groundShape = new btStaticPlaneShape(btVector3(0, 1, 0), 0);
  btDefaultMotionState *groundMotionState = new btDefaultMotionState(
      btTransform(btQuaternion(0, 0, 0, 1), btVector3(0, 0, 0)));
  btRigidBody *groundRigidBody =
      new btRigidBody(0, groundMotionState, groundShape, btVector3(0, 0, 0));
  groundRigidBody->setFriction(1.5f);
  // Group 1 (Environment), Mask -1 (Collides with Everything)
  dynamicsWorld->addRigidBody(groundRigidBody, 1, -1);
}
// Global Constraint for Magnet
btPoint2PointConstraint *magnetConstraint = nullptr;

void createLink(btRigidBody *&body, RobotLink *&link, float mass,
                const btVector3 &pos, btCollisionShape *shape,
                const std::string &meshName, glm::vec3 color,
                const std::string &meshName_unused,
                glm::vec3 color_unused, // Overload fix
                glm::vec3 visualOffset = glm::vec3(0),
                glm::vec3 visualRotRPY = glm::vec3(0), bool disableColl = true,
                int group = 1, int mask = -1) {

  btVector3 localInertia(0, 0, 0);

  if (mass > 0)
    shape->calculateLocalInertia(mass, localInertia);
  btDefaultMotionState *motionState =
      new btDefaultMotionState(btTransform(btQuaternion(0, 0, 0, 1), pos));
  body = new btRigidBody(mass, motionState, shape, localInertia);
  // High friction to prevent slipping/splits
  body->setFriction(1.5f);
  dynamicsWorld->addRigidBody(body, group, mask);

  if (disableColl) {
    body->setActivationState(DISABLE_DEACTIVATION);
  }
  link = new RobotLink(body, color);

  if (meshName == "cylinder") {
    btCylinderShapeZ *cyl = static_cast<btCylinderShapeZ *>(shape);
    if (cyl) {
      btVector3 ext = cyl->getHalfExtentsWithMargin();
      link->createCylinderShape(ext.x(), ext.z() * 2.0f);

    } else {
      link->createCylinderShape(0.1f, 0.05f); // Fallback (Wheels)
    }

  } else if (meshName == "box") {
    // Procedural Box Visual
    btBoxShape *box = static_cast<btBoxShape *>(shape);
    if (box) {
      btVector3 ext = box->getHalfExtentsWithMargin();
      link->createBoxShape(ext.x() * 2.0f, ext.y() * 2.0f, ext.z() * 2.0f);

    } else {
      link->createBoxShape(0.02f, 0.08f, 0.01f);
    }

  } else if (meshName == "custom" || meshName == "none") {
    // Skip visual generation (Handled by append* calls or FFP)
  } else {
    link->loadMesh(MESH_BASE_PATH + meshName);
  }

  link->visualOffset = glm::translate(glm::mat4(1.0f), visualOffset);
  link->visualType = meshName; // Store type
  glm::mat4 rot(1.0f);
  rot = glm::rotate(rot, visualRotRPY.x, glm::vec3(1, 0, 0));
  rot = glm::rotate(rot, visualRotRPY.y, glm::vec3(0, 1, 0));
  rot = glm::rotate(rot, visualRotRPY.z, glm::vec3(0, 0, 1));
  link->visualRotation = rot;
  robotLinks.push_back(link);
}

// --- COLORS ---
// --- COLORS (STRICT PALETTE) ---
// ============================================================
// === INDUSTRIAL AGV PRODUCT PALETTE =========================
// ============================================================

// Environment
const glm::vec3 SCENE_BG_COLOR(0.05f, 0.05f, 0.08f); // Deep Space Visual
const glm::vec3 COLOR_GROUND(0.15f, 0.15f, 0.18f);   // Dark Platform
const glm::vec3 COLOR_GRID(0.0f, 0.8f, 0.8f);        // Cyan Grid

// --- AGV BODY ---
// AeroBot Shell (Metal)
const glm::vec3 COLOR_SHELL(0.4f, 0.4f, 0.45f);

// Internal Frame (Matte Black)
const glm::vec3 COLOR_FRAME(0.05f, 0.05f, 0.05f);

// Top Plate (Deep Blue)
const glm::vec3 COLOR_TOP_PLATE(0.1f, 0.2f, 0.4f);
// 【中文提示】如果老师问：“能不能换个颜色？比如把车身改成红色？”
// [English Hint] "Can you change the robot's color?"
// Please modify COLOR_SHELL, COLOR_FRAME etc.
// Format is (Red, Green, Blue), range 0.0 - 1.0.
// e.g. Red is (1.0f, 0.0f, 0.0f).

// Status Lights (Neon Purple)
const glm::vec3 COLOR_STATUS_BLUE(0.8f, 0.2f, 1.0f);

// --- ROBOT ARM ---
// Arm Links (Silver/Titanium)
const glm::vec3 COLOR_ARM_LINK(0.5f, 0.5f, 0.55f);

// Joints (Dark Accent)
const glm::vec3 COLOR_ARM_JOINT(0.1f, 0.1f, 0.1f);

// Functional Accents (Neon Cyan)
const glm::vec3 COLOR_ACCENT_ORANGE(0.0f, 0.9f, 0.9f);

// ============================================================
// === LEGACY COLOR ALIASES (DO NOT DELETE) ===================
// ============================================================
// Ensure your existing code compiles without major changes

const glm::vec3 COLOR_CHASSIS = COLOR_SHELL;
const glm::vec3 COLOR_CHASSIS_DARK = COLOR_FRAME;
const glm::vec3 COLOR_CHASSIS_LIGHT = COLOR_TOP_PLATE;

const glm::vec3 COLOR_ARM = COLOR_ARM_LINK;
const glm::vec3 COLOR_LIFT = COLOR_TOP_PLATE;
const glm::vec3 COLOR_COLUMN = COLOR_ARM_JOINT;

const glm::vec3 COLOR_ACCENT = COLOR_ACCENT_ORANGE;
const glm::vec3 COLOR_ORANGE = COLOR_ACCENT_ORANGE;
const glm::vec3 COLOR_GOLD = COLOR_ACCENT_ORANGE;
const glm::vec3 COLOR_RED = COLOR_ACCENT_ORANGE;

const glm::vec3 COLOR_BLACK = COLOR_FRAME;
const glm::vec3 COLOR_DARK_GREY = COLOR_FRAME;
const glm::vec3 COLOR_GREY = COLOR_ARM_LINK;
const glm::vec3 COLOR_TEAL = COLOR_STATUS_BLUE;

// === ROBOTIC ARM CREATION (6-DOF) ===
void createArm(btRigidBody *parentBody, btVector3 attachOffset, int armIndex,
               float scale = 1.0f) {
  // --- CONFIGURATION ---
  // Dimensions & Masses from final.cpp
  float armMass = 2.0f * scale; // Increased from 1.0/0.02 for Stability
  float fingerMass = 0.05f * scale;

  // Calculate Base Spawn Position (Approximate, Constraint will snap it)
  // final.cpp: Base at 0.65, Trunk at 0.6. Offset 0.05.
  // We use attachOffset relative to parent.
  btTransform parentTrans;
  parentBody->getMotionState()->getWorldTransform(parentTrans);
  btVector3 spawnBasePos = parentTrans * attachOffset;

  int myGroup = 1;
  int myMask = -1;

  // 1. ARM BASE (Shoulder Yaw)
  btRigidBody *baseBody;
  RobotLink *baseLink;

  createLink(
      baseBody, baseLink, 5.0f * scale, spawnBasePos,
      new btBoxShape(btVector3(0.03f * scale, 0.03f * scale, 0.03f * scale)),
      "hip.stl", COLOR_ARM, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
      true, myGroup, myMask);
  // ============================================================
  // === ANTI-SWAY BASE STABILIZATION ===========================
  // ============================================================

  // Strong angle damping: Suppresses vehicle sway
  baseBody->setDamping(0.8f, 0.95f);
  baseBody->setAngularVelocity(btVector3(0, 0, 0));
  baseBody->setLinearVelocity(btVector3(0, 0, 0));

  // Prevent Bullet from suddenly bouncing when inactive
  baseBody->setActivationState(DISABLE_DEACTIVATION);

  // Increase friction to prevent "sliding"
  baseBody->setFriction(1.5f);

  // ------------------------------------------------------------
  // ALIGN BASE INITIAL ORIENTATION TO PARENT
  // ------------------------------------------------------------
  btTransform parentWorld;
  parentBody->getMotionState()->getWorldTransform(parentWorld);
  btMatrix3x3 parentBasis = parentWorld.getBasis();

  // Force base world rotation = parent world rotation
  btTransform baseInit;
  baseInit.setIdentity();
  baseInit.setOrigin(spawnBasePos);
  baseInit.setRotation(parentWorld.getRotation());

  baseBody->setWorldTransform(baseInit);
  baseBody->getMotionState()->setWorldTransform(baseInit);

  // ------------------------------------------------------------
  // 6-DOF CONSTRAINT: LOCK POSITION + LOCK X/Z ROT, FREE Y ROT
  // ------------------------------------------------------------
  btTransform frameInParent, frameInBase;

  // Frame in parent: position = attachOffset, rotation = parent basis
  frameInParent.setIdentity();
  frameInParent.setOrigin(attachOffset);
  frameInParent.setBasis(parentWorld.getBasis());

  // Frame in base: local origin, aligned
  frameInBase.setIdentity();

  btGeneric6DofConstraint *baseLock = new btGeneric6DofConstraint(
      *parentBody, *baseBody, frameInParent, frameInBase, true);

  // Lock translation
  baseLock->setLinearLowerLimit(btVector3(0, 0, 0));
  baseLock->setLinearUpperLimit(btVector3(0, 0, 0));

  // Lock X and Z rotation
  // baseLock->setAngularLowerLimit(btVector3(0, -1e30f, 0));
  // baseLock->setAngularUpperLimit(btVector3(0, 1e30f, 0));
  // Lock X/Z, Y completely released (no constraints applied)
  // Only allow rotation around the Y-axis (Yaw), lock Roll/Pitch
  baseLock->setAngularLowerLimit(btVector3(0, -SIMD_PI, 0));
  baseLock->setAngularUpperLimit(btVector3(0, SIMD_PI, 0));

  // Completely lock translation
  baseLock->setLinearLowerLimit(btVector3(0, 0, 0));
  baseLock->setLinearUpperLimit(btVector3(0, 0, 0));

  dynamicsWorld->addConstraint(baseLock, true);

  // ------------------------------------------------------------
  // --- YAW HINGE (ALIGNED WITH PARENT FRAME) ---

  btVector3 pivA = attachOffset;              // Parent pivot
  btVector3 pivB(0.0f, -0.03f * scale, 0.0f); // Base bottom

  // IMPORTANT: use parent-local Y axis
  // btVector3 axis = parentBasis * btVector3(0, 1, 0);
  // IMPORTANT: hinge axis MUST be local-space, constant
  btVector3 localYawAxis(0, 1, 0);

  // btHingeConstraint *yawJoint =
  // new btHingeConstraint(*parentBody, *baseBody, pivA, pivB, axis, axis);
  btHingeConstraint *yawJoint =
      new btHingeConstraint(*parentBody, *baseBody, pivA, pivB,
                            localYawAxis, // parent local Y
                            localYawAxis  // base local Y
      );

  yawJoint->setLimit(-1.5f, 1.5f);
  yawJoint->setOverrideNumSolverIterations(50);
  yawJoint->setBreakingImpulseThreshold(1e6);

  dynamicsWorld->addConstraint(yawJoint, true);

  robotJoints.push_back({yawJoint, "arm_yaw", 0.0f,
                         60.0f, // kp (stiffer)
                         8.0f,  // kd (critical: joint brake)
                         50.0f, // maxImpulse (prevents slapping)
                         -1, armIndex});

  // 2. UPPER ARM (Shoulder Pitch)
  // Scale 2.5x: Length 0.50m. Center shifts up.
  btVector3 upperPos =
      spawnBasePos +
      btVector3(0, 0.28f * scale, 0); // BaseTop(0.03) + HalfLen(0.25)

  btRigidBody *upperBody;
  RobotLink *upperLink;
  // Capsule Radius 0.04m, Height 0.80m (visual is ~0.9m)
  createLink(upperBody, upperLink, armMass * 2.0f, upperPos,
             new btCapsuleShape(0.04f * scale, 0.80f * scale), "thigh.stl",
             COLOR_ARM, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, myGroup, myMask);
  upperLink->createBoxShape(0.032f * scale, 0.42f * scale, 0.032f * scale);
  // ===== CABLE CHANNEL (UPPER ARM) =====
  upperLink->appendBoxShape(
      glm::vec3(0.035f * scale, 0.0f, 0.0f),
      glm::vec3(0.008f * scale, 0.30f * scale, 0.015f * scale),
      COLOR_CHASSIS_DARK);

  // Shoulder joint housing (thicker)
  upperLink->appendBoxShape(
      glm::vec3(0, -0.4f * scale, 0),
      glm::vec3(0.075f * scale, 0.07f * scale, 0.075f * scale), COLOR_CHASSIS);

  // [VISUAL OVERHAUL] Mechanical Arm Shell
  // 1. Core Beam (Already created as box)
  // 2. Outer Armor Plating (Slightly larger, offset)
  upperLink->appendBoxShape(
      glm::vec3(0, 0, 0),
      glm::vec3(0.06f * scale, 0.35f * scale, 0.06f * scale), COLOR_ARM);
  // 3. Side Strengthening Ribs
  upperLink->appendBoxShape(
      glm::vec3(0.055f * scale, 0, 0),
      glm::vec3(0.01f * scale, 0.25f * scale, 0.04f * scale), COLOR_ARM * 0.9f);
  upperLink->appendBoxShape(
      glm::vec3(-0.055f * scale, 0, 0),
      glm::vec3(0.01f * scale, 0.25f * scale, 0.04f * scale), COLOR_ARM * 0.9f);

  // [VISUAL DECOR] Joint Caps (Shoulder Pivot)
  upperLink->appendCylinderShape(glm::vec3(0, 0.35f * scale, 0), 0.06f * scale,
                                 0.03f * scale, COLOR_ACCENT);
  upperBody->setFriction(1.5f);
  upperBody->setDamping(0.8f, 0.95f); // High Angular Damping to stop shake

  // Joint: Base to Upper (Pitch)
  // final.cpp: pivBase(0, 0.03, 0), pivUpper(0, -0.075, 0)
  btVector3 pivBase(0.0f, 0.03f * scale, 0.0f); // Top of Base
  btVector3 pivUpper(0.0f, -0.45f * scale,
                     0.0f); // Bottom of Upper (0.90 height -> Half 0.45)
  btVector3 axisPitch = parentBasis * btVector3(1, 0, 0); // X-Axis

  // -- Shoulder Visual Joint (Cylinder) --
  // final.cpp creates a separate body. We'll do the same to match "Replace
  // Design" instruction exactly.
  btRigidBody *shoulderVis;
  RobotLink *shoulderVisLink;
  btVector3 shoulderVisPos = spawnBasePos + btVector3(0, 0.06f, 0); // Approx

  // Cylinder Z-Axis(0.015, 0.025, 0.015) -> Rotate 90 Y?
  // final.cpp: createCylinderShape(0.015, 0.025...), rot(0,0,1.57) ??
  // final.cpp line 721 comments: "Rotate 90 deg around Z".
  // Let's copy logic: Z-Cylinder, Rot Z 90.
  createLink(shoulderVis, shoulderVisLink, 0.001f, shoulderVisPos,
             new btCylinderShapeZ(btVector3(0.015f, 0.015f, 0.025f)),
             "cylinder", COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0),
             glm::vec3(0, 0, 1.57f), true, myGroup, myMask);

  shoulderVis->setActivationState(DISABLE_DEACTIVATION);
  shoulderVis->setCollisionFlags(shoulderVis->getCollisionFlags() |
                                 btCollisionObject::CF_NO_CONTACT_RESPONSE);

  btHingeConstraint *sVisJoint =
      new btHingeConstraint(*baseBody, *shoulderVis, btVector3(0, 0.03f, 0),
                            btVector3(0, 0, 0), axisPitch, axisPitch);
  sVisJoint->setLimit(0, 0);
  dynamicsWorld->addConstraint(sVisJoint, true);

  // Real Shoulder Joint
  btHingeConstraint *shoulderJoint = new btHingeConstraint(
      *baseBody, *upperBody, pivBase, pivUpper, axisPitch, axisPitch);
  shoulderJoint->setLimit(-2.0f, 2.0f);
  dynamicsWorld->addConstraint(shoulderJoint, true);

  robotJoints.push_back(
      {shoulderJoint, "arm_shoulder", 0.0f, 50.0f, 8.0f, 100.0f, -1, armIndex});

  // 3. LOWER ARM (Elbow Pitch)
  // Pos: Upper + Dist(0.45+0.45 = 0.90)
  btVector3 lowerPos = upperPos + btVector3(0, 0.90f * scale, 0);

  btRigidBody *lowerBody;
  RobotLink *lowerLink;
  // Capsule 0.04 x 0.80
  createLink(lowerBody, lowerLink, armMass * 2.0f, lowerPos,
             new btCapsuleShape(0.04f * scale, 0.80f * scale), "calf.stl",
             COLOR_ARM, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, myGroup, myMask);
  lowerLink->createBoxShape(0.028f * scale, 0.40f * scale, 0.028f * scale);
  // ===== CABLE CHANNEL (LOWER ARM) =====
  lowerLink->appendBoxShape(
      glm::vec3(0.030f * scale, 0.0f, 0.0f),
      glm::vec3(0.007f * scale, 0.28f * scale, 0.014f * scale),
      COLOR_CHASSIS_DARK);
  // ===== WRIST CABLE ENTRY =====
  lowerLink->appendBoxShape(
      glm::vec3(0.030f * scale, -0.42f * scale, 0.0f),
      glm::vec3(0.012f * scale, 0.02f * scale, 0.02f * scale), COLOR_CHASSIS);

  // [VISUAL OVERHAUL] Lower Arm Detailing
  // 1. Tapered-look Main Shell (Box + Offset Box)
  // Elbow joint housing
  lowerLink->appendBoxShape(
      glm::vec3(0, 0.38f * scale, 0),
      glm::vec3(0.07f * scale, 0.065f * scale, 0.07f * scale), COLOR_CHASSIS);

  // Wrist joint housing
  lowerLink->appendBoxShape(
      glm::vec3(0, -0.4f * scale, 0),
      glm::vec3(0.075f * scale, 0.055f * scale, 0.075f * scale), COLOR_CHASSIS);

  lowerLink->appendBoxShape(
      glm::vec3(0, 0.1f * scale, 0),
      glm::vec3(0.05 * scale, 0.30f * scale, 0.05f * scale), COLOR_ARM);

  // 2. Wrist Housing Block
  lowerLink->appendBoxShape(
      glm::vec3(0, -0.40f * scale, 0),
      glm::vec3(0.055f * scale, 0.06f * scale, 0.06f * scale), COLOR_CHASSIS);

  // [VISUAL DECOR] Joint Caps (Elbow Pivot)
  lowerLink->appendCylinderShape(glm::vec3(0, 0.40f * scale, 0), 0.06f * scale,
                                 0.03f * scale, COLOR_ACCENT);
  lowerBody->setFriction(1.5f);
  lowerBody->setDamping(0.8f, 0.95f); // High Angular Damping

  // Joint: Upper to Lower (Pitch)
  // pivUp: Top of Upper (0.45)
  // pivLow: Bottom of Lower (-0.45)
  btVector3 pivUp(0.0f, 0.45f * scale, 0.0f);
  btVector3 pivLow(0.0f, -0.45f * scale, 0.0f);

  // -- Elbow Visual Joint --
  btVector3 elbowVisPos = upperPos + btVector3(0, 0.075f * scale, 0);
  btRigidBody *elbowVis;
  RobotLink *elbowVisLink;
  createLink(elbowVis, elbowVisLink, 0.001f, elbowVisPos,
             new btCylinderShapeZ(
                 btVector3(0.015f * scale, 0.015f * scale, 0.015f * scale)),
             "cylinder", COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0),
             glm::vec3(0, 1.57f, 0), true, myGroup,
             myMask); // final.cpp used Y-rot here

  elbowVis->setActivationState(DISABLE_DEACTIVATION);
  elbowVis->setCollisionFlags(elbowVis->getCollisionFlags() |
                              btCollisionObject::CF_NO_CONTACT_RESPONSE);

  btHingeConstraint *eVisJoint = new btHingeConstraint(
      *upperBody, *elbowVis, btVector3(0, 0.075f * scale, 0),
      btVector3(0, 0, 0), axisPitch, axisPitch);
  eVisJoint->setLimit(0, 0);
  dynamicsWorld->addConstraint(eVisJoint, true);

  // Real Elbow Joint
  btHingeConstraint *elbowJoint = new btHingeConstraint(
      *upperBody, *lowerBody, pivUp, pivLow, axisPitch, axisPitch);
  elbowJoint->setLimit(-2.0f, 2.0f);
  dynamicsWorld->addConstraint(elbowJoint, true);

  robotJoints.push_back(
      {elbowJoint, "arm_elbow", 0.0f, 50.0f, 8.0f, 100.0f, -1, armIndex});

  // 4. WRIST (Static Block)
  btVector3 wristPos =
      lowerPos +
      btVector3(0, 0.49f * scale, 0); // Tip of Lower (0.45 + clearance 0.04)

  btRigidBody *wristBody;
  RobotLink *wristLink;
  // Box Visual slightly bigger

  createLink(wristBody, wristLink, 0.1f * scale, wristPos,
             new btCylinderShapeX(
                 btVector3(0.025f * scale, 0.035f * scale, 0.035f * scale)),
             "cylinder", COLOR_ORANGE, "unused", glm::vec3(0), glm::vec3(0),
             glm::vec3(0, 1.5708f, 0), true, myGroup, myMask);
  wristBody->setFriction(1.5f);
  wristBody->setActivationState(DISABLE_DEACTIVATION);
  wristBody->setActivationState(DISABLE_DEACTIVATION);
  wristBody->setDamping(0.5f, 0.8f); // High Angular Damping

  // [MAGNET SUPPORT] Capture Wrist Body
  gWristBodies.push_back(wristBody);

  // Joint: Lower to Wrist (ROLL - Y Axis)
  btVector3 pivArmTip(0, 0.45f * scale, 0); // Top of Lower
  btVector3 pivWristBase(0, 0, 0);
  btVector3 axisRoll = parentBasis * btVector3(0, 1, 0);

  btHingeConstraint *wristJoint = new btHingeConstraint(
      *lowerBody, *wristBody, pivArmTip, pivWristBase, axisRoll, axisRoll);
  wristJoint->setLimit(-1.57f, 1.57f);
  dynamicsWorld->addConstraint(wristJoint, true);

  robotJoints.push_back(
      {wristJoint, "arm_wrist_roll", 0.0f, 10.0f, 8.57f, 10.0f, -1, armIndex});

  // --- FINGERS ---
  // Hinge Axis X (1,0,0) -> Rotates Y-vector into Z-vector
  // (Pinch/Spread)
  btVector3 axisGrip = parentBasis * btVector3(1, 0, 0); // X-Axis

  // Left Finger
  // Wider Separation: +/- 0.06 (12cm gap) for easier grabbing
  btVector3 lFingerPos = wristPos + btVector3(0, 0.06f * scale, 0.06f * scale);
  btRigidBody *lFinger;
  RobotLink *lLink;

  // [MODIFIED] Compound Shape: Finger + Shovel Tip
  btCompoundShape *lComp = new btCompoundShape();

  // 1. Main Finger Body
  btTransform tFin;
  tFin.setIdentity();
  btVector3 finHalfExt(0.06f * scale, 0.08f * scale, 0.015f * scale);
  lComp->addChildShape(tFin, new btBoxShape(finHalfExt));

  // 2. Shovel Tip (Scoop)

  createLink(lFinger, lLink, 0.02f * scale, lFingerPos, lComp, "box",
             COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, myGroup, myMask);
  lLink->vertices.clear();
  lLink->normals.clear();

  // Manual Visuals for Compound
  lLink->appendBoxShape(
      glm::vec3(0, 0, 0),
      glm::vec3(finHalfExt.x(), finHalfExt.y(), finHalfExt.z()), COLOR_ACCENT);

  // --- SHOVEL / GRIPPER BAR (LEFT) ---
  btTransform tGrip;
  tGrip.setIdentity();
  float gripBarY = 0.1f * scale; // ★ 唯一的真实位置

  // 关键：放在 finger 尖端（比 finHalfExt.y 还要靠前）
  tGrip.setOrigin(btVector3(0, gripBarY, 0));

  btVector3 gripHalfExt(0.035f * scale, // X: 宽
                        0.045f * scale, // Y: 长
                        0.006f * scale  // Z: 薄
  );

  lComp->addChildShape(tGrip, new btBoxShape(gripHalfExt));
  // --- INNER L-SHAPE LIP (LEFT) ---
  btTransform tLip;
  tLip.setIdentity();

  // 向内（Z 负方向） + 稍微靠前（Y 正）
  // 形成“L 型内凹”
  tLip.setOrigin(btVector3(0.0f, 0.12f * scale,
                           -0.020f * scale // ★ 向内扣
                           ));

  btVector3 lipHalfExt(0.035f * scale, // X 同宽
                       0.015f * scale, // Y 很薄（横挡）
                       0.020f * scale  // Z 有厚度，能兜住物体
  );

  lComp->addChildShape(tLip, new btBoxShape(lipHalfExt));

  lLink->appendBoxShape(
      glm::vec3(0, gripBarY, 0),
      glm::vec3(gripHalfExt.x(), gripHalfExt.y(), gripHalfExt.z()),
      COLOR_ACCENT);
  // --- VISUAL L-SHAPE LIP (LEFT) ---
  lLink->appendBoxShape(
      glm::vec3(0.0f, 0.12f * scale, -0.020f * scale),
      glm::vec3(lipHalfExt.x(), lipHalfExt.y(), lipHalfExt.z()),
      COLOR_ACCENT * 0.9f // 稍暗，区分结构
  );

  lFinger->setFriction(3.0f);
  lFinger->setRollingFriction(0.2f);
  lFinger->setSpinningFriction(0.2f);
  lFinger->setActivationState(DISABLE_DEACTIVATION);

  btVector3 pivL_Wrist(0, 0.0f, 0.06f * scale); // Wider pivot
  btVector3 pivL_Fin(0, -0.06f * scale, 0);     // Taller finger

  btHingeConstraint *lGripJoint = new btHingeConstraint(
      *wristBody, *lFinger, pivL_Wrist, pivL_Fin, axisGrip, axisGrip);
  lGripJoint->setLimit(-0.8f, 0.8f);
  dynamicsWorld->addConstraint(lGripJoint, true);

  // Increased Max Impulse 50->200, Kp 10->100
  robotJoints.push_back(
      {lGripJoint, "grip_left", 0.3f, 40.0f, 8.0f, 60.0f, -1, armIndex});

  // Right Finger
  btVector3 rFingerPos = wristPos + btVector3(0, 0.06f * scale, -0.06f * scale);
  btRigidBody *rFinger;
  RobotLink *rLink;

  // [MODIFIED] Compound Shape: Finger + Shovel Tip
  btCompoundShape *rComp = new btCompoundShape();

  // Redeclare transforms/sizes to avoid scope issues
  btTransform tFinR;
  tFinR.setIdentity();
  btVector3 finHalfExtR(0.06f * scale, 0.08f * scale, 0.015f * scale);

  /*
  btTransform tTipR;
  tTipR.setIdentity();
  tTipR.setOrigin(btVector3(0, 0.12f * scale, 0));
  btVector3 tipHalfExtR(0.075f * scale, 0.05f * scale, 0.005f * scale);
  */

  // 1. Main Finger Body
  rComp->addChildShape(tFinR, new btBoxShape(finHalfExtR));

  createLink(rFinger, rLink, 0.02f * scale, rFingerPos, rComp, "box",
             COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, myGroup, myMask);
  rLink->vertices.clear();
  rLink->normals.clear();

  // Manual Visuals
  rLink->appendBoxShape(
      glm::vec3(0, 0, 0),
      glm::vec3(finHalfExtR.x(), finHalfExtR.y(), finHalfExtR.z()),
      COLOR_ACCENT);

  // --- SHOVEL / GRIPPER BAR (LEFT) ---
  btTransform tGripR;
  tGripR.setIdentity();

  // Critical: Place at finger tip (before finHalfExt.y)
  tGripR.setOrigin(btVector3(0, gripBarY, 0));

  btVector3 gripHalfExtR(0.035f * scale, // X: Width
                         0.045f * scale, // Y: Length
                         0.006f * scale  // Z: Thin
  );

  rComp->addChildShape(tGripR, new btBoxShape(gripHalfExtR));

  // --- INNER L-SHAPE LIP (RIGHT) ---
  btTransform tLipR;
  tLipR.setIdentity();

  // Inward (negative Z direction) + slightly forward (positive Y)
  // Forms an "L-shaped concavity"
  tLipR.setOrigin(btVector3(0.0f, 0.12f * scale,
                            +0.020f * scale // ★Reverse inward curl
                            ));

  btVector3 lipHalfExtR(0.035f * scale, // X: Same width
                        0.015f * scale, // Y: Very thin (crossbar)
                        0.020f * scale  // Z: Has thickness, can catch objects
  );

  rComp->addChildShape(tLipR, new btBoxShape(lipHalfExtR));

  rLink->appendBoxShape(
      glm::vec3(0, gripBarY, 0),
      glm::vec3(gripHalfExtR.x(), gripHalfExtR.y(), gripHalfExtR.z()),
      COLOR_ACCENT);
  // --- VISUAL L-SHAPE LIP (RIGHT) ---
  rLink->appendBoxShape(
      glm::vec3(0.0f, 0.12f * scale, +0.020f * scale),
      glm::vec3(lipHalfExtR.x(), lipHalfExtR.y(), lipHalfExtR.z()),
      COLOR_ACCENT * 0.9f // Slightly darker, to distinguish structure
  );

  rFinger->setFriction(10.0f);
  rFinger->setRollingFriction(1.0f);
  rFinger->setSpinningFriction(1.0f);
  rFinger->setActivationState(DISABLE_DEACTIVATION);

  btVector3 pivR_Wrist(0, 0.0f, -0.06f * scale);
  btVector3 pivR_Fin(0, -0.06f * scale, 0);

  btHingeConstraint *rGripJoint = new btHingeConstraint(
      *wristBody, *rFinger, pivR_Wrist, pivR_Fin, axisGrip, axisGrip);
  rGripJoint->setLimit(-0.5f, 0.0f);
  dynamicsWorld->addConstraint(rGripJoint, true);

  rGripJoint->setLimit(-0.5f, 0.0f);
  dynamicsWorld->addConstraint(rGripJoint, true);

  robotJoints.push_back(
      {rGripJoint, "grip_right", -0.3f, 40.0f, 8.0f, 60.0f, -1, armIndex});
}

// === NEW PROPS ===
void createMetalCup(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Cup: Cylinder 0.04 radius, 0.12 height
  // Mass 0.2kg
  createLink(body, link, 0.2f, pos,
             new btCylinderShape(btVector3(0.04f, 0.06f, 0.04f)), "cylinder",
             glm::vec3(0.8f, 0.8f, 0.85f), "unused", glm::vec3(0));
  body->setFriction(0.8f);
  body->setRollingFriction(0.1f);
  gCrates.push_back(body);
}

void createToolBlock(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Box 0.1 x 0.05 x 0.05
  // Mass 0.5kg
  createLink(body, link, 0.5f, pos,
             new btBoxShape(btVector3(0.05f, 0.025f, 0.025f)), "box",
             glm::vec3(0.4f, 0.2f, 0.1f), "unused", glm::vec3(0));
  body->setFriction(1.0f);
  gCrates.push_back(body);
}

void createTeapot(btVector3 pos) {
  // Compound Shape: Cylinder Body + Box Handle + Cylinder Spout
  btCompoundShape *comp = new btCompoundShape();

  // Body: Radius 0.05, Height 0.08
  btTransform tBody;
  tBody.setIdentity();
  comp->addChildShape(tBody,
                      new btCylinderShape(btVector3(0.05f, 0.04f, 0.05f)));

  // Handle: Box on side (X+)
  btTransform tHandle;
  tHandle.setIdentity();
  tHandle.setOrigin(btVector3(0.04f, 0, 0));
  comp->addChildShape(tHandle, new btBoxShape(btVector3(0.02f, 0.03f, 0.01f)));

  btRigidBody *body;
  RobotLink *link;
  createLink(body, link, 0.4f, pos, comp, "custom", glm::vec3(0.9f, 0.1f, 0.1f),
             "unused", glm::vec3(0));

  // Visuals
  link->appendCylinderShape(glm::vec3(0, 0, 0), 0.05f, 0.04f,
                            glm::vec3(0.9f, 0.1f, 0.1f));
  link->appendBoxShape(glm::vec3(0.04f, 0, 0), glm::vec3(0.02f, 0.03f, 0.01f),
                       glm::vec3(0.2f, 0.2f, 0.2f));

  body->setFriction(0.8f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: TEAPOT (GLUT) ===
void createGlutTeapot(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Box Shape for Physics (Approximation)
  // Teapot size 0.12 approx
  createLink(body, link, 0.4f, pos,
             new btBoxShape(btVector3(0.08f, 0.05f, 0.05f)), "glut_teapot",
             glm::vec3(0.9f, 0.1f, 0.1f), "unused", glm::vec3(0));
  body->setFriction(0.9f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.12f); // Teapot size
}

// === INTERACTIVE PROP: RUBIK CUBE (GLUT) ===
void createGlutCube(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Box Shape 0.1
  createLink(body, link, 0.5f, pos,
             new btBoxShape(btVector3(0.05f, 0.05f, 0.05f)), "glut_cube",
             glm::vec3(0.0f, 0.5f, 1.0f), "unused", glm::vec3(0));
  body->setFriction(0.8f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.1f); // Cube side length
}

// === INTERACTIVE PROP: SPHERE / BALL (GLUT) ===
void createGlutSphere(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Sphere Radius 0.1
  createLink(body, link, 0.3f, pos, new btSphereShape(0.1f), "glut_sphere",
             glm::vec3(0.2f, 0.8f, 0.2f), "unused", glm::vec3(0));
  body->setFriction(0.9f);
  body->setRollingFriction(0.2f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.1f); // Sphere radius
}

// === INTERACTIVE PROP: CONE (GLUT) ===
void createGlutCone(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Cone Radius 0.1 Height 0.2
  createLink(body, link, 0.3f, pos, new btConeShape(0.1f, 0.2f), "glut_cone",
             glm::vec3(1.0f, 0.5f, 0.0f), "unused", glm::vec3(0));
  body->setFriction(0.9f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.1f, 0.2f, 0.0f); // Base, Height
}

// === INTERACTIVE PROP: TORUS / RING (GLUT) ===
void createGlutTorus(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Cylinder Approximation for Torus
  // Radius 0.1, Height 0.08
  createLink(body, link, 0.4f, pos,
             new btCylinderShape(btVector3(0.1f, 0.04f, 0.1f)), "glut_torus",
             glm::vec3(0.6f, 0.2f, 0.6f), "unused", glm::vec3(0));
  body->setFriction(1.0f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.04f, 0.1f, 0.0f); // Inner, Outer
}

// === INTERACTIVE PROP: CYLINDER (GLUT) ===
void createGlutCylinder(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Cylinder Radius 0.05, Height 0.2
  createLink(
      body, link, 0.3f, pos, new btCylinderShape(btVector3(0.05f, 0.1f, 0.05f)),
      "glut_cylinder", glm::vec3(0.7f, 0.7f, 0.7f), "unused", glm::vec3(0));
  body->setFriction(0.9f);
  gCrates.push_back(body);
  link->visualScale = glm::vec3(0.05f, 0.2f, 0.0f); // Radius, Height
}

// === INTERACTIVE PROP: DUMBBELL / WEIGHT ===
void createGlutDumbbell(btVector3 pos) {
  btCompoundShape *comp = new btCompoundShape();
  // Bar: Cylinder 0.008r, 0.2h (Thinner)
  btTransform tb;
  tb.setIdentity();
  comp->addChildShape(tb, new btCylinderShape(btVector3(0.008f, 0.1f, 0.008f)));
  // Weight 1: Sphere at end 1
  btTransform tw1;
  tw1.setIdentity();
  tw1.setOrigin(btVector3(0, 0, 0.12f));
  comp->addChildShape(tw1, new btSphereShape(0.06f));
  // Weight 2: Sphere at end 2
  btTransform tw2;
  tw2.setIdentity();
  tw2.setOrigin(btVector3(0, 0, -0.12f));
  comp->addChildShape(tw2, new btSphereShape(0.06f));

  btRigidBody *body;
  RobotLink *link;
  createLink(body, link, 2.5f, pos, comp, "custom",
             glm::vec3(0.2f, 0.2f, 0.25f), "unused", glm::vec3(0));
  // Manual visuals for compound
  link->appendCylinderShape(glm::vec3(0), 0.008f, 0.2f, glm::vec3(0.3f));
  link->appendSphereShape(glm::vec3(0, 0, 0.12f), 0.06f, glm::vec3(0.15f));
  link->appendSphereShape(glm::vec3(0, 0, -0.12f), 0.06f, glm::vec3(0.15f));

  body->setFriction(1.0f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: FIRE EXTINGUISHER ===
void createGlutFireExtinguisher(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Physics: Cylinder 0.06r, 0.35h
  createLink(body, link, 2.0f, pos,
             new btCylinderShape(btVector3(0.06f, 0.175f, 0.06f)), "cylinder",
             glm::vec3(0.85f, 0.1f, 0.1f), "unused", glm::vec3(0));
  // Add a small nozzle/head visual
  link->appendBoxShape(glm::vec3(0, 0.18f, 0), glm::vec3(0.02f, 0.04f, 0.06f),
                       glm::vec3(0.1f));
  body->setFriction(0.7f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: BRICK ===
void createGlutBrick(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Heavy clay brick
  createLink(body, link, 1.8f, pos,
             new btBoxShape(btVector3(0.1f, 0.04f, 0.05f)), "box",
             glm::vec3(0.6f, 0.3f, 0.2f), "unused", glm::vec3(0));
  body->setFriction(1.2f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: BOTTLE / CANISTER ===
void createGlutBottle(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Cylinder with cone top
  createLink(body, link, 0.2f, pos,
             new btCylinderShape(btVector3(0.04f, 0.08f, 0.04f)), "cylinder",
             glm::vec3(0.9f, 0.9f, 0.95f), "unused", glm::vec3(0));
  // Lid visual
  link->appendCylinderShape(glm::vec3(0, 0.09f, 0), 0.02f, 0.04f,
                            glm::vec3(0.1f, 0.1f, 0.3f));
  body->setFriction(0.9f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: INDUSTRIAL PIPE SEGMENT ===
void createGlutIndustrialPipe(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Large metal pipe cylinder
  createLink(body, link, 4.0f, pos,
             new btCylinderShape(btVector3(0.12f, 0.4f, 0.12f)), "cylinder",
             glm::vec3(0.5f, 0.52f, 0.55f), "unused", glm::vec3(0));
  body->setFriction(0.5f); // Slippery metal
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: HAMMER (Mjölnir style) ===
void createGlutHammer(btVector3 pos) {
  btCompoundShape *handleHead = new btCompoundShape();
  // Handle: Cylinder 0.012r, 0.25h (Thinner)
  btTransform th;
  th.setIdentity();
  handleHead->addChildShape(
      th, new btCylinderShape(btVector3(0.012f, 0.12f, 0.012f)));
  // Head: Box 0.12 x 0.08 x 0.08
  btTransform tHead;
  tHead.setIdentity();
  tHead.setOrigin(btVector3(0, 0.14f, 0));
  handleHead->addChildShape(tHead,
                            new btBoxShape(btVector3(0.06f, 0.04f, 0.04f)));

  btRigidBody *body;
  RobotLink *link;
  createLink(body, link, 1.2f, pos, handleHead, "glut_hammer",
             glm::vec3(0.4f, 0.4f, 0.45f), "unused", glm::vec3(0));
  // Override visual for custom compound
  link->visualType = "glut_hammer";
}

// === INTERACTIVE PROP: INDUSTRIAL NUT ===
void createGlutIndustrialNut(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Use Torus for visual, Cylinder for physics
  createLink(body, link, 0.4f, pos,
             new btCylinderShape(btVector3(0.08f, 0.03f, 0.08f)), "glut_torus",
             glm::vec3(0.7f, 0.7f, 0.0f), "unused", glm::vec3(0));
  link->visualScale = glm::vec3(0.03f, 0.07f, 0.0f); // Inner, Outer
  body->setFriction(1.2f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: OIL BARREL ===
void createGlutOilBarrel(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  createLink(body, link, 5.0f, pos,
             new btCylinderShape(btVector3(0.15f, 0.25f, 0.15f)),
             "glut_cylinder", glm::vec3(0.1f, 0.1f, 0.6f), "unused",
             glm::vec3(0));
  link->visualScale = glm::vec3(0.15f, 0.5f, 0.0f);
  body->setFriction(0.6f);
  gCrates.push_back(body);
}

// === INTERACTIVE PROP: TOOLBOX (Pro) ===
void createGlutToolbox(btVector3 pos) {
  btRigidBody *body;
  RobotLink *link;
  // Box 0.15 x 0.1 x 0.1
  createLink(body, link, 1.5f, pos,
             new btBoxShape(btVector3(0.075f, 0.05f, 0.05f)), "glut_cube",
             glm::vec3(0.8f, 0.1f, 0.1f), "unused", glm::vec3(0));
  link->visualScale = glm::vec3(0.15f, 0.1f, 0.1f);
  body->setFriction(1.0f);
  gCrates.push_back(body);
}

// === ASSEMBLE AEROBOT UNIT =================================
void assembleAeroBotUnit() {
  float startY = 0.6f; // Lowered spawn height

  // Create Unit Cube Visual for Scaling fixes (Chassis Walls)
  if (!unitCubeVisual) {
    unitCubeVisual = new RobotLink(nullptr, glm::vec3(1));
    unitCubeVisual->createBoxShape(0.5f, 0.5f, 0.5f);
  }

  // === CHASSIS: COMPOUND SHAPE (Base + 4 Walls) ===
  btCompoundShape *chassisCompound = new btCompoundShape();

  // Base plate
  btVector3 baseExtents(0.5f, 0.02f, 0.5f);
  btTransform localBase;
  localBase.setIdentity();
  chassisCompound->addChildShape(localBase, new btBoxShape(baseExtents));

  // Walls
  float wallH = 0.40f;
  float wallT = 0.02f;

  btVector3 fbExtents(0.5f, wallH, wallT);
  btVector3 lrExtents(wallT, wallH, 0.5f);

  // 【中文提示】如果老师问：“能不能把机器人变大/变宽？”
  // [English Hint] "Can you make the robot bigger/wider?"
  // 这里控制的是机器人的物理碰撞箱大小。
  // 修改上面的 wallH (高度) 或者 0.5f (半长/半宽)。
  // 注意：修改这里只会改变物理，视觉模型在下面的 appendBoxShape
  // 也需要对应修改。

  btTransform tF, tB, tL, tR;
  tF.setIdentity();
  tF.setOrigin(btVector3(0, wallH, 0.5f));
  tB.setIdentity();
  tB.setOrigin(btVector3(0, wallH, -0.5f));
  tL.setIdentity();
  tL.setOrigin(btVector3(-0.5f, wallH, 0));
  tR.setIdentity();
  tR.setOrigin(btVector3(0.5f, wallH, 0));

  chassisCompound->addChildShape(tF, new btBoxShape(fbExtents));
  chassisCompound->addChildShape(tB, new btBoxShape(fbExtents));
  chassisCompound->addChildShape(tL, new btBoxShape(lrExtents));
  chassisCompound->addChildShape(tR, new btBoxShape(lrExtents));

  // Create chassis body
  RobotLink *trunkLink;
  createLink(gTrunkBody, trunkLink, 80.0f, btVector3(0, startY, 0),
             chassisCompound, "box", COLOR_SHELL, "unused", glm::vec3(0),
             glm::vec3(0), glm::vec3(0), true, 8, 1);

  gTrunkBody->setLinearFactor(btVector3(1, 1, 1));
  gTrunkBody->setAngularFactor(btVector3(0, 1, 0)); // keep upright

  // ================= VISUAL DECOR =================
  if (!trunkLink)
    return;

  float visualWallH = wallH;

  // ----- WALLS (Outer Shell) -----
  trunkLink->appendBoxShape(glm::vec3(0, visualWallH, 0.5f),
                            glm::vec3(0.5f, visualWallH, 0.02f), COLOR_SHELL);
  trunkLink->appendBoxShape(glm::vec3(0, visualWallH, -0.5f),
                            glm::vec3(0.5f, visualWallH, 0.02f), COLOR_SHELL);
  trunkLink->appendBoxShape(glm::vec3(-0.5f, visualWallH, 0),
                            glm::vec3(0.02f, visualWallH, 0.5f), COLOR_SHELL);
  trunkLink->appendBoxShape(glm::vec3(0.5f, visualWallH, 0),
                            glm::vec3(0.02f, visualWallH, 0.5f), COLOR_SHELL);

  // ----- LOWER BASE (Frame) -----
  trunkLink->appendBoxShape(glm::vec3(0, -0.12f, 0),
                            glm::vec3(0.60f, 0.10f, 0.60f), COLOR_FRAME);

  // ----- MID BODY (Inner Core) -----
  trunkLink->appendBoxShape(glm::vec3(0, 0.04f, 0),
                            glm::vec3(0.46f, 0.13f, 0.46f), COLOR_FRAME);

  // ----- LIFT OPENING LIP -----
  trunkLink->appendBoxShape(glm::vec3(0, 0.18f, 0),
                            glm::vec3(0.38f, 0.02f, 0.38f), COLOR_TOP_PLATE);

  // ----- CHAMFER ILLUSION (Top Corners) -----
  float c = 0.03f;
  float cx = 0.45f;
  float cy = 0.13f;

  trunkLink->appendBoxShape(glm::vec3(cx, cy, cx), glm::vec3(c, c, c),
                            COLOR_TOP_PLATE);
  trunkLink->appendBoxShape(glm::vec3(-cx, cy, cx), glm::vec3(c, c, c),
                            COLOR_TOP_PLATE);
  trunkLink->appendBoxShape(glm::vec3(cx, cy, -cx), glm::vec3(c, c, c),
                            COLOR_TOP_PLATE);
  trunkLink->appendBoxShape(glm::vec3(-cx, cy, -cx), glm::vec3(c, c, c),
                            COLOR_TOP_PLATE);

  // ----- SIDE PANELS -----
  trunkLink->appendBoxShape(glm::vec3(0.52f, 0.04f, 0),
                            glm::vec3(0.03f, 0.11f, 0.40f), COLOR_TOP_PLATE);
  trunkLink->appendBoxShape(glm::vec3(-0.52f, 0.04f, 0),
                            glm::vec3(0.03f, 0.11f, 0.40f), COLOR_TOP_PLATE);

  // ----- TOP PLATFORM -----
  trunkLink->appendBoxShape(glm::vec3(0, 0.22f, 0),
                            glm::vec3(0.56f, 0.015f, 0.56f), COLOR_TOP_PLATE);

  // ----- FRONT SENSOR MODULE -----
  trunkLink->appendBoxShape(glm::vec3(0, 0.17f, 0.57f),
                            glm::vec3(0.22f, 0.08f, 0.04f), COLOR_FRAME);
  trunkLink->appendBoxShape(glm::vec3(0, 0.17f, 0.595f),
                            glm::vec3(0.18f, 0.055f, 0.015f), COLOR_FRAME);
  trunkLink->appendBoxShape(glm::vec3(0, 0.17f, 0.615f),
                            glm::vec3(0.05f, 0.025f, 0.008f),
                            COLOR_STATUS_BLUE);

  // ----- STATUS LIGHT BAR -----
  // Outer glow shell
  trunkLink->appendBoxShape(glm::vec3(0, 0.12f, 0.485f),
                            glm::vec3(0.32f, 0.025f, 0.02f),
                            glm::vec3(0.10f, 0.45f, 0.55f));

  // Inner bright core
  trunkLink->appendBoxShape(glm::vec3(0, 0.12f, 0.49f),
                            glm::vec3(0.25f, 0.018f, 0.01f),
                            glm::vec3(0.85f, 0.95f, 1.0f));

  // ----- REAR BATTERY MODULE -----
  trunkLink->appendBoxShape(glm::vec3(0, 0.06f, -0.58f),
                            glm::vec3(0.38f, 0.12f, 0.08f), COLOR_FRAME);

  for (int i = -2; i <= 2; ++i) {
    trunkLink->appendBoxShape(glm::vec3(i * 0.08f, 0.06f, -0.67f),
                              glm::vec3(0.03f, 0.08f, 0.01f), COLOR_TOP_PLATE);
  }

  // ============================================================
  // ROBOT HEAD / CAMERA MODULE (+X Face)
  // ============================================================
  // Neck
  trunkLink->appendBoxShape(glm::vec3(0.52f, 0.50f, 0.0f),
                            glm::vec3(0.04f, 0.08f, 0.04f), COLOR_FRAME);
  // Head
  trunkLink->appendBoxShape(glm::vec3(0.54f, 0.62f, 0.0f),
                            glm::vec3(0.06f, 0.05f, 0.08f), COLOR_STATUS_BLUE);
  // Eyes (Cyan Glow)
  trunkLink->appendBoxShape(glm::vec3(0.605f, 0.62f, 0.035f),
                            glm::vec3(0.005f, 0.015f, 0.015f),
                            glm::vec3(0.0f, 1.0f, 1.0f));
  trunkLink->appendBoxShape(glm::vec3(0.605f, 0.62f, -0.035f),
                            glm::vec3(0.005f, 0.015f, 0.015f),
                            glm::vec3(0.0f, 1.0f, 1.0f));
  // Antenna
  trunkLink->appendCylinderShape(glm::vec3(0.50f, 0.72f, -0.04f), 0.005f, 0.12f,
                                 COLOR_FRAME);

  // REAR BATTERY MODULE (-X Face)
  // Big Vertical Cylinder
  trunkLink->appendCylinderShape(glm::vec3(-0.60f, 0.15f, 0.0f), 0.12f, 0.35f,
                                 glm::vec3(0.2f, 0.8f, 0.2f));
  // Connector Box
  trunkLink->appendBoxShape(glm::vec3(-0.54f, 0.15f, 0.0f),
                            glm::vec3(0.06f, 0.10f, 0.08f), COLOR_FRAME);

  // ============================================================
  // === LIFTING PLATFORM (6DoF, NO TILT, VERTICAL ONLY) ===
  // ============================================================

  btRigidBody *liftBody;
  RobotLink *liftLink;

  // --------------------
  // Platform Geometry
  // --------------------
  // Half chassis area, thicker for stability
  btVector3 liftExtents(0.075f, 0.05f, 0.075f);

  // Initial world position
  btVector3 liftStartPos = btVector3(0, startY + 0.4f, 0.15f);

  // IMPORTANT: give lift sufficient mass
  createLink(liftBody, liftLink,
             8.0f, // << MUCH HEAVIER THAN BEFORE
             liftStartPos, new btBoxShape(liftExtents), "box", COLOR_RED,
             "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0), true, 8, 1);

  // High angular damping to suppress residual micro-oscillation
  liftBody->setDamping(0.4f, 0.98f);

  // ------------------------------------------------------------
  // 6DoF CONSTRAINT: ONLY ALLOW VERTICAL TRANSLATION
  // ------------------------------------------------------------

  btTransform frameChassis, frameLift;
  frameChassis.setIdentity();
  frameLift.setIdentity();

  // Anchor point inside chassis
  frameChassis.setOrigin(btVector3(0, 0.4f, 0.15f));
  // Lift local origin
  frameLift.setOrigin(btVector3(0, 0, 0));

  // Create 6DoF constraint
  lift6dof = new btGeneric6DofConstraint(*gTrunkBody, *liftBody, frameChassis,
                                         frameLift, true);

  // --------------------
  // Linear limits
  // --------------------
  // X locked, Y allowed, Z locked
  lift6dof->setLinearLowerLimit(btVector3(0.0f, 0.0f, 0.0f));
  lift6dof->setLinearUpperLimit(btVector3(0.0f, 1.6f, 0.0f)); // max lift height

  // --------------------
  // Angular limits (CRITICAL)
  // --------------------
  // Lock ALL rotation: no pitch, no roll, no yaw
  lift6dof->setAngularLowerLimit(btVector3(0.0f, 0.0f, 0.0f));
  lift6dof->setAngularUpperLimit(btVector3(0.0f, 0.0f, 0.0f));

  // Add to world
  dynamicsWorld->addConstraint(lift6dof, true);

  // ------------------------------------------------------------
  // OPTIONAL: MOTOR-DRIVEN LIFT CONTROL (UP / DOWN)
  // ------------------------------------------------------------
  // Axis index: 1 = Y axis
  auto *linMotor = lift6dof->getTranslationalLimitMotor();
  linMotor->m_enableMotor[1] = true;
  linMotor->m_targetVelocity[1] = 0.0f;
  linMotor->m_maxMotorForce[1] = 800.0f;

  // (In your input loop, just change m_targetVelocity[1])

  // (Using Global lift6dof)

  // === ARM 1 (On Lift) === (ARM A)
  // [FIX] Lower offset to 0.06m (Just above 0.05 extent) to Snap to Plate
  createArm(liftBody, btVector3(0, 0.06f, 0), 0);

  // === ARM 2 (On Sliding Rail) === (ARM B)
  // 1. Create Rail Carriage Body
  btRigidBody *railCarriageBody;
  RobotLink *railCarriageLink;
  // Start at the same position where Arm 2 was: (0, startY + 0.82f, -0.5f)
  btVector3 carriagePos(0, startY + 0.82f, -0.5f);

  createLink(railCarriageBody, railCarriageLink, 5.0f, carriagePos,
             new btBoxShape(btVector3(0.08f, 0.01f, 0.08f)), "box",
             COLOR_DARK_GREY, "unused", glm::vec3(0), glm::vec3(0),
             glm::vec3(0), true, 8, 1);

  railCarriageBody->setFriction(1.5f);
  railCarriageBody->setDamping(0.8f, 0.95f); // High damping for stability

  // 1b. Create Extension Rails (Visual/Physical)
  // Left Extension
  btRigidBody *extLBody;
  RobotLink *extLLink;
  createLink(extLBody, extLLink, 1.0f, carriagePos,
             new btBoxShape(btVector3(0.4f, 0.015f, 0.06f)), "box",
             COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, 8, 1);
  extLBody->setFriction(0.5f);

  // Right Extension
  btRigidBody *extRBody;
  RobotLink *extRLink;
  createLink(extRBody, extRLink, 1.0f, carriagePos,
             new btBoxShape(btVector3(0.4f, 0.015f, 0.06f)), "box",
             COLOR_ACCENT, "unused", glm::vec3(0), glm::vec3(0), glm::vec3(0),
             true, 8, 1);
  extRBody->setFriction(0.5f);

  // 1c. Create Extension Sliders
  // Left: Slides -X relative to Chassis
  {
    btTransform tA, tB;
    tA.setIdentity();
    tB.setIdentity();
    tA.setOrigin(btVector3(0.5f, 0.8f, -0.5f)); // Left Edge
    tB.setOrigin(btVector3(0.5f, 0, 0));        // Offset Center
    railExtL = new btSliderConstraint(*gTrunkBody, *extLBody, tA, tB, true);
    railExtL->setLowerLinLimit(0.0f);
    railExtL->setUpperLinLimit(0.0f); // Initially Locked
    railExtL->setPoweredLinMotor(true);
    railExtL->setMaxLinMotorForce(100.0f);
    dynamicsWorld->addConstraint(railExtL, true);
  }
  // Right: Slides +X relative to Chassis
  {
    btTransform tA, tB;
    tA.setIdentity();
    tB.setIdentity();
    tA.setOrigin(btVector3(-0.5f, 0.8f, -0.5f)); // Right Edge
    tB.setOrigin(btVector3(-0.5f, 0, 0));        // Offset Center
    railExtR = new btSliderConstraint(*gTrunkBody, *extRBody, tA, tB, true);
    railExtR->setLowerLinLimit(0.0f);
    railExtR->setUpperLinLimit(0.0f); // Initially Locked
    railExtR->setPoweredLinMotor(true);
    railExtR->setMaxLinMotorForce(100.0f);
    dynamicsWorld->addConstraint(railExtR, true);
  }

  // 2. Create Slider Constraint (Chassis <-> Carriage)
  btTransform localAh, localBh;
  localAh.setIdentity();
  localBh.setIdentity();

  // Rail Axis: X Axis (1,0,0).
  // By default, btSliderConstraint uses X axis. Check rotation.
  // We want carriage to slide along X relative to Chassis.
  // Chassis frame local anchor: (0, 0.8f, -0.5f)
  localAh.setOrigin(btVector3(0, 0.82f, -0.5f));

  // Carriage frame local anchor: (0, 0, 0)
  localBh.setOrigin(btVector3(0, 0, 0));

  // Default slider axis is X. No rotation needed if strictly X sliding.

  railSlider = new btSliderConstraint(*gTrunkBody, *railCarriageBody, localAh,
                                      localBh, true);

  railSlider->setLowerLinLimit(-0.6f); // Allow Left Move by Default
  railSlider->setUpperLinLimit(0.6f);  // Slide out 0.6m
  railSlider->setPoweredLinMotor(true);
  railSlider->setMaxLinMotorForce(500.0f);
  railSlider->setTargetLinMotorVelocity(0.0f); // Hold position (velocity 0)

  dynamicsWorld->addConstraint(railSlider, true);

  // 3. Attach Arm 2 to Carriage
  // Offset relative to Carriage is 0, since Carriage is already at Arm pos.
  createArm(railCarriageBody, btVector3(0, 0.04f, 0), 1,
            0.7f); // Scale 0.7, Slight Y offset for visual stacking

  // === WHEELS (Visual + Physics Support) ===
  // [FIX] Widen Wheelbase to prevent Chassis "Chin" from hitting ground
  // Chassis X Extent is 0.5. Wheels must be > 0.5 + radius approx.
  float wheel_x_off = 0.60f;
  float wheel_z_off = 0.35f; // Slight increase for stability
  float wheel_y_off = -0.10f;

  float x_sign[4] = {1, 1, -1, -1};
  float y_sign[4] = {-1, 1, -1, 1};

  for (int i = 0; i < 4; ++i) {
    float px = x_sign[i] * wheel_x_off;
    float pz = y_sign[i] * wheel_z_off;
    btVector3 wheelPos(px, startY + wheel_y_off, pz);

    btRigidBody *wheelBody;
    RobotLink *wheelLink;

    createLink(wheelBody, wheelLink, 5.0f, wheelPos,
               new btCylinderShapeZ(btVector3(0.14f, 0.14f, 0.06f)), "cylinder",
               glm::vec3(0.1f, 0.1f, 0.1f), "unused", glm::vec3(0),
               glm::vec3(0), glm::vec3(0), true, 8, 1);

    wheelBody->setFriction(0.5f); // Low friction for Omni-slide look
    btVector3 wheelAxis(0, 0, 1);
    btVector3 pivA(px, wheel_y_off, pz);
    btVector3 pivB(0, 0, 0);

    btHingeConstraint *wheelJoint = new btHingeConstraint(
        *gTrunkBody, *wheelBody, pivA, pivB, wheelAxis, wheelAxis);

    wheelJoint->enableAngularMotor(true, 0, 200.0f);
    dynamicsWorld->addConstraint(wheelJoint, true);
    // Track wheels but we will drive Chassis directly for Omni feel
    robotJoints.push_back(
        {wheelJoint, "wheel", 0.0f, 0.0f, 0.0f, 10.0f, i, -1});
  }
}
// === CONSTRUCT FACTORY ZONE =================================
void constructFactoryZone() {

  // ============================================================
  // 1️⃣ FLOOR MARKING LINES
  // ============================================================
  {
    btRigidBody *lineBody;
    RobotLink *lineLink;

    createLink(lineBody, lineLink, 0.0f, btVector3(0, 0.001f, 0),
               new btBoxShape(btVector3(0.05f, 0.001f, 6.0f)), "box",
               glm::vec3(0.95f, 0.85f, 0.15f), "floor_line", glm::vec3(0),
               glm::vec3(0), glm::vec3(0), false, 0, 0);
  }

  // ============================================================
  // 2️⃣ RESISTIVE DOOR CHAMBER (Replaces Electrical Cabinet)
  // ============================================================
  {
    btRigidBody *cabinetBody;
    RobotLink *cabinetLink;

    // Original Physics Block: (4.0, 1.0, 0.0) Size (0.6, 1.0, 0.4)
    // PHYSICS REMAINS UNCHANGED (Rule)
    createLink(cabinetBody, cabinetLink, 0.0f, btVector3(4.0f, 1.0f, 0.0f),
               new btBoxShape(btVector3(0.6f, 1.0f, 0.4f)), "box",
               glm::vec3(0.5f, 0.5f, 0.55f), "cabinet",
               glm::vec3(0), // Industrial Gray
               glm::vec3(0), glm::vec3(0), false, 0, 0);

    // [VISUAL OVERWRITE] Clear the default box and build Hollow Chamber
    cabinetLink->vertices.clear();
    cabinetLink->normals.clear();

    float w = 0.6f;   // Half Width (X)
    float h = 1.0f;   // Half Height (Y)
    float d = 0.4f;   // Half Depth (Z)
    float th = 0.05f; // Wall Thickness

    // 1. Back Wall (at Z = -d + th)
    cabinetLink->appendBoxShape(glm::vec3(0, 0, -d + th), glm::vec3(w, h, th),
                                COLOR_FRAME);
    // 2. Left Wall (at X = -w + th)
    cabinetLink->appendBoxShape(glm::vec3(-w + th, 0, 0), glm::vec3(th, h, d),
                                COLOR_FRAME);
    // 3. Right Wall (at X = +w - th)
    cabinetLink->appendBoxShape(glm::vec3(w - th, 0, 0), glm::vec3(th, h, d),
                                COLOR_FRAME);
    // 4. Top Wall (at Y = h - th)
    cabinetLink->appendBoxShape(glm::vec3(0, h - th, 0), glm::vec3(w, th, d),
                                COLOR_FRAME);
    // 5. Bottom Wall (at Y = -h + th)
    cabinetLink->appendBoxShape(glm::vec3(0, -h + th, 0), glm::vec3(w, th, d),
                                COLOR_FRAME);

    // Front is OPEN (Physically).

    // ============================================================
    // 3️⃣ PHYSICAL DOOR & HANDLE
    // ============================================================
    // Door Logic:
    // - Hinge is at Right Front Corner: (4.6, 1.0, 0.44).
    // - Door extends -X (Left) when closed.

    btRigidBody *doorBody;
    RobotLink *doorLink;

    // Door Dimensions
    float doorW = 1.2f;   // Width
    float doorH = 2.0f;   // Height
    float doorTh = 0.05f; // Thickness

    // Collision Shape: Compound (Panel + Handle)
    btCompoundShape *doorCompound = new btCompoundShape();

    // 1. Panel (Centered relative to COG)
    // Hinge @ (4.6, ...). Panel extends Left.
    btCollisionShape *panelShape =
        new btBoxShape(btVector3(doorW / 2.0f, doorH / 2.0f, doorTh / 2.0f));
    btTransform panelTrans;
    panelTrans.setIdentity();
    panelTrans.setOrigin(btVector3(-doorW / 2.0f, 0, 0)); // Extend Left
    doorCompound->addChildShape(panelTrans, panelShape);

    // 2. Handle (Improved Grasping)
    // Larger and Sticking out further (Z=0.15)
    // Vertical Cylinder: Radius 0.025 (Dia 0.05), Height 0.4
    // btCylinderShape args are axis half-extents. Y-axis is height (0.2 half).
    btCollisionShape *handleShape =
        new btCylinderShape(btVector3(0.025f, 0.2f, 0.025f));
    btTransform handleTrans;
    handleTrans.setIdentity();
    // Outside of the door = +Z (same as door normal)
    float handleZ = +(doorTh * 0.5f + 0.03f);
    handleTrans.setOrigin(btVector3(-doorW + 0.12f, 0.10f, handleZ));

    // doorCompound->addChildShape(handleTrans, handleShape);

    // Create Link (Dynamic Body, Mass = 5.0kg)
    // World Position = Hinge Position = (4.6, 1.0, 0.44)
    createLink(doorBody, doorLink, 5.0f, btVector3(4.6f, 1.0f, 0.44f),
               doorCompound, "compound", glm::vec3(0.55f, 0.55f, 0.60f),
               "door_phys", glm::vec3(0), glm::vec3(0), glm::vec3(0), false, 0,
               0);
    btRigidBody *handleBody;
    RobotLink *handleLink;

    createLink(handleBody, handleLink,
               0.5f, // Light
               btVector3(4.6f, 1.10f, 0.44f + handleZ),
               new btCylinderShape(btVector3(0.03f, 0.20f, 0.03f)), "cylinder",
               COLOR_BLACK, "handle", glm::vec3(0), glm::vec3(0), glm::vec3(0),
               false, 1, -1);

    // Let the handle "stick" to the door
    btTransform tA, tB;
    tA.setIdentity();
    tB.setIdentity();
    tA.setOrigin(btVector3(-doorW + 0.12f, 0.10f, handleZ));
    tB.setOrigin(btVector3(0, 0, 0));

    btFixedConstraint *handleFix =
        new btFixedConstraint(*doorBody, *handleBody, tA, tB);

    dynamicsWorld->addConstraint(handleFix, true);

    // Register Handle as Grabbable
    gCrates.push_back(handleBody);

    // FORCE DOOR INITIAL CLOSED STATE
    btTransform doorInit;
    doorInit.setIdentity();
    doorInit.setOrigin(btVector3(4.6f, 1.0f, 0.44f));
    doorInit.setRotation(btQuaternion(btVector3(0, 1, 0), 0.0f));

    doorBody->setWorldTransform(doorInit);
    doorBody->getMotionState()->setWorldTransform(doorInit);
    doorBody->setAngularVelocity(btVector3(0, 0, 0));

    // Visuals for Render Loop (RobotLink)
    // 1. Panel (Restored)
    doorLink->appendBoxShape(
        glm::vec3(-doorW / 2.0f, 0, 0),
        glm::vec3(doorW / 2.0f, doorH / 2.0f, doorTh / 2.0f),
        glm::vec3(0.5f, 0.5f, 0.55f));

    // 2. Handle Removed from 'doorLink' because it is now 'handleLink'
    // (separate body)

    // Hinge Constraint
    // Connect to World (Static). PivotA = (4.6, 1.0, 0.44).
    btHingeConstraint *doorHinge = new btHingeConstraint(
        *doorBody, btVector3(0, 0, 0), btVector3(0, 1, 0), true);

    // Limits: -90 to 0 degrees (Outward)
    doorHinge->setLimit(-SIMD_HALF_PI, 0.0f);

    // === ASSISTIVE DOOR OPENING (VISUAL / LIGHT PHYSICS) ===
    doorBody->setDamping(0.02f, 0.995f); // Strong Angular Damping

    // Slight assist to make the door "easier to open"
    doorHinge->enableAngularMotor(false, 0.0f, 0.0f);

    dynamicsWorld->addConstraint(doorHinge, true);
  }
}

GLfloat lightPos[] = {4.0f, 5.0f, 1.0f, 1.0f};
GLfloat groundPlane[4] = {0.0f, 1.0f, 0.0f, -0.2f};

void myShadowMatrix(GLfloat plane[4], GLfloat light[4]) {
  GLfloat dot = plane[0] * light[0] + plane[1] * light[1] +
                plane[2] * light[2] + plane[3] * light[3];
  GLfloat shadowMat[16];
  shadowMat[0] = dot - light[0] * plane[0];
  shadowMat[4] = 0.0f - light[0] * plane[1];
  shadowMat[8] = 0.0f - light[0] * plane[2];
  shadowMat[12] = 0.0f - light[0] * plane[3];

  shadowMat[1] = 0.0f - light[1] * plane[0];
  shadowMat[5] = dot - light[1] * plane[1];
  shadowMat[9] = 0.0f - light[1] * plane[2];
  shadowMat[13] = 0.0f - light[1] * plane[3];

  shadowMat[2] = 0.0f - light[2] * plane[0];
  shadowMat[6] = 0.0f - light[2] * plane[1];
  shadowMat[10] = dot - light[2] * plane[2];
  shadowMat[14] = 0.0f - light[2] * plane[3];

  shadowMat[3] = 0.0f - light[3] * plane[0];
  shadowMat[7] = 0.0f - light[3] * plane[1];
  shadowMat[11] = 0.0f - light[3] * plane[2];
  shadowMat[15] = dot - light[3] * plane[3];

  glMultMatrixf(shadowMat);
}

// RENDER LOOP
void displaySimulationFrame() {
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);

  glUseProgram(shader->program); // ❗❗ Force Restore shader
  glViewport(0, 0, SCR_WIDTH, SCR_HEIGHT);
  // 【中文提示】如果老师问：“能不能改变背景颜色？”
  // [English Hint] "Can you change the background color?"
  // Please modify glClearColor(R, G, B, A) below.
  // Example: (0.0f, 0.0f, 0.0f, 1.0f) is Pure Black.
  glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  shader->use();

  glm::mat4 viewMatrix = camera.GetViewMatrix();
  glUniformMatrix4fv(glGetUniformLocation(shader->program, "view"), 1, GL_FALSE,
                     &viewMatrix[0][0]);
  glUniformMatrix4fv(glGetUniformLocation(shader->program, "projection"), 1,
                     GL_FALSE, &projection[0][0]);

  // Light Uniforms (Point Lights)
  // Factory Ceiling Lamps
  // GROUND
  glm::mat4 model = glm::mat4(1.0f);
  glUniformMatrix4fv(glGetUniformLocation(shader->program, "model"), 1,
                     GL_FALSE, &model[0][0]);
  // Ground Color: White for Texture
  glUniform3f(glGetUniformLocation(shader->program, "objectColor"), 1.0f, 1.0f,
              1.0f);

  // Pattern 1: Grid
  glUniform1i(glGetUniformLocation(shader->program, "patternType"), 1);

  // Bind Texture
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, textureWood);
  glUniform1i(glGetUniformLocation(shader->program, "texture1"), 0);
  glUniform1i(glGetUniformLocation(shader->program, "useTexture"), 1); // Enable

  glBindVertexArray(groundVAO);
  glDrawArrays(GL_TRIANGLES, 0, 6);

  glUniform1i(glGetUniformLocation(shader->program, "useTexture"),
              0); // Disable for others
  // ROBOT LINKS
  for (RobotLink *link : robotLinks) {
    if (!link->body)
      continue; // Safety

    // Determine Pattern Type
    int pType = 0;
    // Check if it causes visual issues
    if (link->color.x > 0.7f && link->color.y < 0.2f && link->color.z < 0.2f) {
      pType = 2; // Hazard Stripes for Lift
    }
    glUniform1i(glGetUniformLocation(shader->program, "patternType"), pType);
    btTransform trans;
    link->body->getMotionState()->getWorldTransform(trans);
    btVector3 pos = trans.getOrigin();
    btQuaternion rot = trans.getRotation();

    glm::mat4 model =
        glm::translate(glm::mat4(1.0f), glm::vec3(pos.x(), pos.y(), pos.z()));
    model *= glm::mat4_cast(glm::quat(rot.w(), rot.x(), rot.y(), rot.z()));
    // Apply visual Offset & Rotation
    model *= link->visualOffset;
    model *= link->visualRotation;
    model *= link->coordCorrection; // STL Y-up to Z-up correction if
                                    // needed, or procedural

    glUniformMatrix4fv(glGetUniformLocation(shader->program, "model"), 1,
                       GL_FALSE, &model[0][0]);
    glUniform3f(glGetUniformLocation(shader->program, "objectColor"),
                link->color.x, link->color.y, link->color.z);

    // GLUT Primitive Handling
    if (link->visualType.find("glut_") == 0) {
      glUseProgram(0); // Switch to FFP
      glMatrixMode(GL_PROJECTION);
      glLoadMatrixf(&projection[0][0]);

      glMatrixMode(GL_MODELVIEW);
      glLoadMatrixf(&view[0][0]);
      glEnable(GL_LIGHTING);       // Ensure Lighting
      glEnable(GL_LIGHT0);         // Ensure Light 0
      glEnable(GL_RESCALE_NORMAL); // Handle Scaling
      glEnable(GL_COLOR_MATERIAL);
      glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

      // Shadow
      // Define material properties for a "premium" look
      float spec[] = {0.8f, 0.8f, 0.8f, 1.0f};
      float shininess = 64.0f;
      glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spec);
      glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, shininess);

      glPushMatrix();
      glDisable(GL_LIGHTING);   // Shadows don't need light.
      glDisable(GL_DEPTH_TEST); // Disable depth testing (or use
                                // glDepthMask(GL_FALSE)) to prevent Z-Fighting
      glColor3f(0.1f, 0.1f, 0.1f); // Set to black/dark gray
      myShadowMatrix(groundPlane, lightPos);

      // glLoadMatrixf(&model[0][0]); // Apply transformation
      glMultMatrixf(&model[0][0]);

      if (link->visualType == "glut_teapot")
        glutSolidTeapot(link->visualScale.x); // Size
      else if (link->visualType == "glut_cube") {
        glScalef(link->visualScale.x, link->visualScale.y, link->visualScale.z);
        glutSolidCube(1.0); // Base unit cube, scaled
      } else if (link->visualType == "glut_sphere")
        glutSolidSphere(link->visualScale.x, 16, 16); // Radius
      else if (link->visualType == "glut_cone")
        glutSolidCone(link->visualScale.x, link->visualScale.y, 16,
                      16); // Base, Height
      else if (link->visualType == "glut_torus")
        glutSolidTorus(link->visualScale.x, link->visualScale.y, 8,
                       16); // Inner, Outer
      else if (link->visualType == "glut_hammer") {
        // Specialized rendering for Hammer: Handle + Head
        // Handle (Cylinder - using scaled cube as fallback)
        glPushMatrix();
        glTranslatef(0, -0.06f, 0);
        glScalef(0.02f, 0.25f, 0.02f); // Thinner handle
        glutSolidCube(1.0f);
        glPopMatrix();

        // Head (Cube)
        glPushMatrix();
        glTranslatef(0, 0.14f, 0);
        glScalef(0.12f, 0.08f, 0.08f);
        glutSolidCube(1.0f);
        glPopMatrix();
      }
      glEnable(GL_DEPTH_TEST);
      glEnable(GL_LIGHTING);
      glPopMatrix(); // 恢复状态，准备画真身

      glPushMatrix();
      glMultMatrixf(&model[0][0]);
      glColor3f(link->color.x, link->color.y, link->color.z);

      if (link->visualType == "glut_teapot")
        glutSolidTeapot(link->visualScale.x); // Size
      else if (link->visualType == "glut_cube") {
        glScalef(link->visualScale.x, link->visualScale.y, link->visualScale.z);
        glutSolidCube(1.0); // Base unit cube, scaled
      } else if (link->visualType == "glut_sphere")
        glutSolidSphere(link->visualScale.x, 16, 16); // Radius
      else if (link->visualType == "glut_cone")
        glutSolidCone(link->visualScale.x, link->visualScale.y, 16,
                      16); // Base, Height
      else if (link->visualType == "glut_torus")
        glutSolidTorus(link->visualScale.x, link->visualScale.y, 8,
                       16); // Inner, Outer
      else if (link->visualType == "glut_hammer") {
        // Specialized rendering for Hammer: Handle + Head
        // Handle (Cylinder - using scaled cube as fallback)
        glPushMatrix();
        glTranslatef(0, -0.06f, 0);
        glScalef(0.02f, 0.25f, 0.02f); // Thinner handle
        glutSolidCube(1.0f);
        glPopMatrix();

        // Head (Cube)
        glPushMatrix();
        glTranslatef(0, 0.14f, 0);
        glScalef(0.12f, 0.08f, 0.08f);
        glutSolidCube(1.0f);
        glPopMatrix();
      }
      glPopMatrix();
      glUseProgram(shader->program); // Restore Shader
      continue;
    }

    glBindVertexArray(link->vao);
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)link->vertices.size());
  }

  // HACK: Manually Draw 4 VISUAL walls (attached to chassis pos)
  // Get Chassis Transform
  btTransform cTrans;
  gTrunkBody->getMotionState()->getWorldTransform(cTrans);
  btVector3 cPos = cTrans.getOrigin();
  btQuaternion cRot = cTrans.getRotation();
  glm::mat4 cModel =
      glm::translate(glm::mat4(1.0f), glm::vec3(cPos.x(), cPos.y(), cPos.z()));
  cModel *= glm::mat4_cast(glm::quat(cRot.w(), cRot.x(), cRot.y(), cRot.z()));

  // Wall Visual Offsets (Match Compound Shape relative coords)
  // Expanded to 0.5
  glm::vec3 WallOffsets[4] = {
      glm::vec3(0, 0.3f, 0.52f),  // Front
      glm::vec3(0, 0.3f, -0.52f), // Back
      glm::vec3(-0.52f, 0.3f, 0), // Left
      glm::vec3(0.52f, 0.3f, 0)   // Right
  };
  // Expanded scales to 1.0 (2*0.5)
  glm::vec3 WallScales[4] = {glm::vec3(1.02f, 0.6f, 0.04f), // F/B
                             glm::vec3(1.02f, 0.6f, 0.04f),
                             glm::vec3(0.04f, 0.6f, 1.02f), // L/R
                             glm::vec3(0.04f, 0.6f, 1.02f)};

  // Reuse Box VAO (Assuming trunkLink used "box" -> robotLinks[0])
  if (robotLinks.size() > 0) {
    glBindVertexArray(robotLinks[0]->vao); // Use standard box VAO
    // Use Unit Cube VAO if available, otherwise fallback
    if (unitCubeVisual)
      glBindVertexArray(unitCubeVisual->vao);
    glUniform3f(glGetUniformLocation(shader->program, "objectColor"), 0.2f,
                0.2f, 0.2f);

    for (int i = 0; i < 4; i++) {
      glm::mat4 wModel = glm::translate(cModel, WallOffsets[i]);
      wModel = glm::scale(wModel, WallScales[i]);

      glUniformMatrix4fv(glGetUniformLocation(shader->program, "model"), 1,
                         GL_FALSE, &wModel[0][0]);

      // Update Light State Uniform
      glUniform1i(glGetUniformLocation(shader->program, "lightOn"), isLightOn);

      if (unitCubeVisual)
        glDrawArrays(GL_TRIANGLES, 0, (GLsizei)unitCubeVisual->vertices.size());
      else
        glDrawArrays(GL_TRIANGLES, 0, (GLsizei)robotLinks[0]->vertices.size());
    }
  }
  // Reset Pattern to 0
  glUniform1i(glGetUniformLocation(shader->program, "patternType"), 0);

  // === VISUAL SUPPORT COLUMN (TELESCOPING) ===
  // Only draw if Lift exists (lift6dof is valid)
  if (lift6dof && robotLinks.size() > 0) {
    // Re-use Box VAO
    if (unitCubeVisual)
      glBindVertexArray(unitCubeVisual->vao);
    else
      glBindVertexArray(robotLinks[0]->vao);

    glUniform3f(glGetUniformLocation(shader->program, "objectColor"),
                COLOR_COLUMN.x, COLOR_COLUMN.y, COLOR_COLUMN.z);

    // Chassis Transform
    btTransform cTrans;
    gTrunkBody->getMotionState()->getWorldTransform(cTrans);
    btVector3 cPos = cTrans.getOrigin();
    btQuaternion cRot = cTrans.getRotation();
    glm::mat4 cModel = glm::translate(glm::mat4(1.0f),
                                      glm::vec3(cPos.x(), cPos.y(), cPos.z()));
    cModel *= glm::mat4_cast(glm::quat(cRot.w(), cRot.x(), cRot.y(), cRot.z()));

    // Lift Transform
    btTransform lTrans;
    lift6dof->getRigidBodyB().getMotionState()->getWorldTransform(lTrans);
    btVector3 lPos = lTrans.getOrigin(); // World
    // Calculate Extension Length (Visual Only)
    // Base of column is on Chassis at z=-0.35. Top follows lift.
    // Lift range: 0.4m to 1.4m height.
    // Use 0.8m segments to ensure overlap at max 1.4m.

    // 1. OUTER COLUMN (Fixed to Chassis)
    // Size 0.8m. Center at 0.4m.
    glm::mat4 outModel = glm::translate(cModel, glm::vec3(0, -0.2f, -0.35f));
    outModel =
        glm::scale(outModel, glm::vec3(0.12f, 1.8f, 0.12f)); // Wider Outer
    glUniformMatrix4fv(glGetUniformLocation(shader->program, "model"), 1,
                       GL_FALSE, &outModel[0][0]);
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)unitCubeVisual->vertices.size());

    // 2. INNER COLUMN (Fixed to Lift, Telescoping down)
    // Size 0.8m. Center at -0.4m (relative to lift).
    glm::mat4 lModel = glm::translate(glm::mat4(1.0f),
                                      glm::vec3(lPos.x(), lPos.y(), lPos.z()));
    btQuaternion lRot = lTrans.getRotation();
    lModel *= glm::mat4_cast(glm::quat(lRot.w(), lRot.x(), lRot.y(), lRot.z()));

    glm::mat4 inModel = glm::translate(lModel, glm::vec3(0, -1.0f, 0));
    inModel =
        glm::scale(inModel, glm::vec3(0.09f, 1.8f, 0.09f)); // Thinner Inner

    // Slightly lighter color for inner
    glUniform3f(glGetUniformLocation(shader->program, "objectColor"),
                COLOR_COLUMN.x * 1.1f, COLOR_COLUMN.y * 1.1f,
                COLOR_COLUMN.z * 1.1f);
    glUniformMatrix4fv(glGetUniformLocation(shader->program, "model"), 1,
                       GL_FALSE, &inModel[0][0]);
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)unitCubeVisual->vertices.size());
  }
}

// === SCENE CONSTRUCTION FUNCTIONS ===

void createMetalRack(btVector3 pos, btQuaternion rot) {
  // Size: 2m wide, 3m tall, 0.8m deep
  float w = 1.0f; // HalfWidth
  float h = 1.5f; // HalfHeight
  float d = 0.4f; // HalfDepth
  float thickness = 0.02f;

  btTransform trans;
  trans.setIdentity();
  trans.setOrigin(pos);
  trans.setRotation(rot);

  btCompoundShape *rackShape = new btCompoundShape();

  // Posts
  btVector3 postExt(thickness, h, thickness);
  btTransform t;

  // 4 Corner Posts
  t.setIdentity();
  t.setOrigin(btVector3(w, h, d));
  rackShape->addChildShape(t, new btBoxShape(postExt));
  t.setOrigin(btVector3(-w, h, d));
  rackShape->addChildShape(t, new btBoxShape(postExt));
  t.setOrigin(btVector3(w, h, -d));
  rackShape->addChildShape(t, new btBoxShape(postExt));
  t.setOrigin(btVector3(-w, h, -d));
  rackShape->addChildShape(t, new btBoxShape(postExt));

  // Shelves (3 Levels: Bottom, Mid, Top)
  btVector3 shelfExt(w, thickness, d);

  t.setOrigin(btVector3(0, 0.2f, 0));
  rackShape->addChildShape(t, new btBoxShape(shelfExt));
  t.setOrigin(btVector3(0, 1.5f, 0));
  rackShape->addChildShape(t, new btBoxShape(shelfExt));
  t.setOrigin(btVector3(0, 3.0f, 0));
  rackShape->addChildShape(t, new btBoxShape(shelfExt));

  // Static Body
  btRigidBody *rackBody;
  RobotLink *rackLink;
  // Mass 0 = Static
  createLink(rackBody, rackLink, 0.0f, pos, rackShape, "unused",
             glm::vec3(0.4f, 0.4f, 0.45f), "unused", glm::vec3(0), glm::vec3(0),
             glm::vec3(0), true, 1, -1);
  rackBody->setFriction(1.0f);
  rackBody->setWorldTransform(trans); // Apply Rotation

  // Manually Create Visuals to match Compound Shape
  // Posts
  glm::vec3 gPostExt(thickness, h, thickness);
  glm::vec3 rackColor(0.4f, 0.4f, 0.45f); // Lighter Steel
  rackLink->appendBoxShape(glm::vec3(w, h, d), gPostExt, rackColor);
  rackLink->appendBoxShape(glm::vec3(-w, h, d), gPostExt, rackColor);
  rackLink->appendBoxShape(glm::vec3(w, h, -d), gPostExt, rackColor);
  rackLink->appendBoxShape(glm::vec3(-w, h, -d), gPostExt, rackColor);
  // Shelves
  glm::vec3 gShelfExt(w, thickness, d);
  rackLink->appendBoxShape(glm::vec3(0, 0.2f, 0), gShelfExt, rackColor);
  rackLink->appendBoxShape(glm::vec3(0, 1.5f, 0), gShelfExt, rackColor);
  rackLink->appendBoxShape(glm::vec3(0, 3.0f, 0), gShelfExt, rackColor);
}

void createWarehouseStructure() {
  float wallH = 4.0f;     // 8m tall walls (half-ext 4)
  float wallT = 0.2f;     // Thickness
  float roomSize = 15.0f; // 30m wide room

  // Back Wall (Z = -10)
  btRigidBody *wall;
  RobotLink *link;
  glm::vec3 wallColor(0.3f, 0.35f, 0.4f); // Industrial Concrete (Brighter)

  createLink(wall, link, 0.0f, btVector3(0, wallH, -10.0f),
             new btBoxShape(btVector3(roomSize, wallH, wallT)), "unused",
             wallColor, "unused", glm::vec3(0));
  link->createBoxShape(roomSize, wallH, wallT);

  // Side Walls
  createLink(wall, link, 0.0f, btVector3(roomSize / 2, wallH, 0),
             new btBoxShape(btVector3(wallT, wallH, 10.0f)), "unused",
             wallColor, "unused", glm::vec3(0));
  link->createBoxShape(wallT, wallH, 10.0f);

  createLink(wall, link, 0.0f, btVector3(-roomSize / 2, wallH, 0),
             new btBoxShape(btVector3(wallT, wallH, 10.0f)), "unused",
             wallColor, "unused", glm::vec3(0));
  link->createBoxShape(wallT, wallH, 10.0f);

  // Props: Oil Drums (Cylinders)
  createLink(wall, link, 10.0f, btVector3(5, 0.5f, -8),
             new btCylinderShape(btVector3(0.3f, 0.5f, 0.3f)), "cylinder",
             glm::vec3(0.2f, 0.2f, 0.5f), "unused", glm::vec3(0));
  createLink(wall, link, 10.0f, btVector3(5.5, 0.5f, -8.5),
             new btCylinderShape(btVector3(0.3f, 0.5f, 0.3f)), "cylinder",
             glm::vec3(0.2f, 0.2f, 0.5f), "unused", glm::vec3(0));
}

void createCrate(btVector3 startPos) {
  btRigidBody *crateBody;
  RobotLink *crateLink;
  // Size 0.08m (0.04 extents) to fit in gripper
  createLink(crateBody, crateLink, 0.2f, startPos,
             new btBoxShape(btVector3(0.04f, 0.04f, 0.04f)), "box",
             COLOR_ORANGE, "unused", glm::vec3(0));
  crateBody->setFriction(
      1.5f); // Reduced from 10.0 to prevent "Invisible Wall" feel
  crateBody->setRollingFriction(0.1f);
  crateBody->setSpinningFriction(0.1f);
  // Ensure it's active
  crateBody->activate(true);

  // [MAGNET SUPPORT] Register Crate
  gCrateBody = crateBody; // Keep legacy pointer just in case
  gCrates.push_back(crateBody);
}

const char *vertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aTexCoords; // Texture Coords

out vec3 FragPos;
out vec3 Normal;
out vec2 TexCoords;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main() {
    FragPos = vec3(model * vec4(aPos, 1.0));
    Normal = mat3(transpose(inverse(model))) * aNormal;
    TexCoords = aTexCoords; // Pass to Fragment
    gl_Position = projection * view * vec4(FragPos, 1.0);
}
)";

// Phong
const char *fragmentShaderSource = R"(
#version 330 core
out vec4 FragColor;
in vec3 FragPos;
in vec3 Normal;
in vec2 TexCoords; // Receive

uniform vec3 viewPos;
uniform vec3 objectColor;
uniform int patternType; // 0=None, 1=Grid, 2=Strpes
uniform bool lightOn; 

// Texture Support
uniform sampler2D texture1;
uniform bool useTexture;

void main() {
    vec3 baseColor = objectColor;

    // Texture Override
    if (useTexture) {
        // Multiply by objectColor to allow TINTING.
        // This turns grayscale textures into colored ones (e.g. Wood -> Brown).
        baseColor = texture(texture1, TexCoords).rgb * objectColor;
    }

    // 1. GRID PATTERN (Ground) - Mixed with Texture if enabled?
    if (patternType == 1 && !useTexture) { // Disable Grid if Texturing to avoid mess
        float gridSize = 1.0;
        float width = 0.02; // Thin lines
        float gx = step(1.0 - width, mod(FragPos.x, gridSize));
        float gz = step(1.0 - width, mod(FragPos.z, gridSize));
        float grid = max(gx, gz);
        // Grid Color: (0.75, 0.75, 0.75)
        vec3 gridColor = vec3(0.75, 0.75, 0.75); 
        baseColor = mix(objectColor, gridColor, grid);
    }
    
    // 2. HAZARD STRIPES
    if (patternType == 2) {
        float stripeWidth = 0.2;
        float pos = FragPos.x + FragPos.y + FragPos.z;
        float stripe = step(0.5, mod(pos, stripeWidth * 2.0) / stripeWidth);
        baseColor = mix(vec3(0.2, 0.2, 0.22), vec3(0.95, 0.55, 0.10), stripe);
    }

    // LIGHTING: Single Directional White + Ambient
    vec3 lightDir = normalize(vec3(0.5, 1.0, 0.5)); // Sun from top-right
    // 【中文提示】如果老师问：“能不能改变光照方向？”
    // [English Hint] "Can you move the light position?"
    // 请修改上面的 vec3(0.5, 1.0, 0.5)。
    // (X, Y, Z) represents the light direction vector.
    // Example: (0.0, 1.0, 0.0) is Top-Down, (-1.0, 0.0, 0.0) is Side Light.

    vec3 norm = normalize(Normal);
    vec3 viewDir = normalize(viewPos - FragPos);

    vec3 diffuse = vec3(0.0);
    vec3 specular = vec3(0.0);

    if (lightOn) {
        // Diffuse
        float diff = max(dot(norm, lightDir), 0.0);
        diffuse = diff * vec3(1.0, 1.0, 1.0); // White Light
        // 【中文提示】如果老师问：“能不能改变光的颜色？”
        // [English Hint] "Can you change the light color?"
        // 请修改上面的 vec3(1.0, 1.0, 1.0)。
        // e.g. vec3(1.0, 0.0, 0.0) is Red Light.

        // Specular
        float shininess = 32.0;
        float specStrength = 0.5;
        
        // Texture Specular?
        if (useTexture) {
             specStrength = 0.3; // Low spec for floor
        }
        else if (baseColor.r > 0.7 && baseColor.g > 0.7 && baseColor.b > 0.7) { 
           specStrength = 0.9; // Aluminum
           shininess = 64.0;
        }
        if (baseColor.r < 0.3) {
           specStrength = 0.2; // Matte Chassis
        }

        vec3 reflectDir = reflect(-lightDir, norm);
        float spec = pow(max(dot(viewDir, reflectDir), 0.0), shininess);
        specular = specStrength * spec * vec3(1.0, 1.0, 1.0);
    }

    // Ambient (Soft Fill)
    vec3 ambient = 0.4 * baseColor; 

    vec3 result = (ambient + diffuse * baseColor + specular);
    FragColor = vec4(result, 1.0);
}
)";

// Render 2D Bitmap Text
void drawText(const char *text, int x, int y,
              void *font = GLUT_BITMAP_HELVETICA_18) {
  glRasterPos2i(x, y);
  for (const char *c = text; *c != '\0'; c++) {
    glutBitmapCharacter(font, *c);
  }
}

// Draw Industrial Control Interface

void renderHeadsUpDisplay() {
  // —— HARD RESET (CRITICAL) ——
  glUseProgram(0);      // ❗❗ Disconnect GLSL
  glBindVertexArray(0); // ❗❗ Unbind VAO
  glDisable(GL_CULL_FACE);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);

  glPushAttrib(GL_ALL_ATTRIB_BITS); // ❗❗ Not ENABLE_BIT

  // Save State
  glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT);
  glDisable(GL_LIGHTING);
  glDisable(GL_DEPTH_TEST);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Set 2D Ortho
  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  gluOrtho2D(0, SCR_WIDTH, 0, SCR_HEIGHT);

  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();

  // --- A. APPLICATION TITLE (Top-Left) ---
  // Panel BG
  glColor4f(0.05f, 0.05f, 0.1f, 0.8f); // Dark Blue-Grey
  glBegin(GL_QUADS);
  glVertex2i(10, SCR_HEIGHT - 90);
  glVertex2i(550, SCR_HEIGHT - 90);
  glVertex2i(550, SCR_HEIGHT - 10);
  glVertex2i(10, SCR_HEIGHT - 10);
  glEnd();

  // Text
  glColor3f(0.0f, 1.0f, 1.0f); // Cyan
  drawText("AEROBOT-Z : Warehouse Robot Simulation", 20, SCR_HEIGHT - 35,
           GLUT_BITMAP_HELVETICA_18);
  glColor3f(0.7f, 0.7f, 0.8f); // Light Grey
  drawText("Simulation Core v2.0 - Physics-Based Engine", 20, SCR_HEIGHT - 55,
           GLUT_BITMAP_8_BY_13);
  glColor3f(1.0f, 1.0f, 0.0f); // Yellow
  drawText("CST305 Computer Graphics", 20, SCR_HEIGHT - 75,
           GLUT_BITMAP_HELVETICA_18);

  // --- B. CONTROL PANEL (Left Side) ---
  int ctrlX = 10;
  int ctrlY = SCR_HEIGHT / 2 - 120; // Vertically centered-ish
  int ctrlH = 430;
  int ctrlW = 380;

  // Panel BG
  glColor4f(0.0f, 0.0f, 0.0f, 0.6f); // Semi-transparent Black
  glBegin(GL_QUADS);
  glVertex2i(ctrlX, ctrlY);
  glVertex2i(ctrlX + ctrlW, ctrlY);
  glVertex2i(ctrlX + ctrlW, ctrlY + ctrlH);
  glVertex2i(ctrlX, ctrlY + ctrlH);
  glEnd();

  // Controls Text
  int ty = ctrlY + ctrlH - 25;
  int tx = ctrlX + 15;
  void *font = GLUT_BITMAP_8_BY_13;

  glColor3f(0.4f, 0.8f, 1.0f); // Pale Blue
  drawText("CONTROLS:", tx, ty, GLUT_BITMAP_HELVETICA_18);
  ty -= 30;
  drawText("[W / A / S / D]  Camera Move (Fly)", tx, ty, font);
  ty -= 25;
  drawText("[E / Q]          Camera Move Up / Down", tx, ty, font);
  ty -= 25;
  drawText("[R / F]          Lift Platform Up / Down", tx, ty, font);
  ty -= 25;
  drawText("[P]              Pause / Resume", tx, ty, font);
  ty -= 25;
  drawText("[SPACE]          Gripper Release / Grab", tx, ty, font);
  ty -= 25;
  drawText("[C]              Reset Grippers (Open All)", tx, ty, font);
  ty -= 25;
  drawText("[B]              Toggle Lights (ON/OFF)", tx, ty, font);
  ty -= 25;
  drawText("[V]              Cinematic Flyover", tx, ty, font);
  ty -= 25;
  // 【中文提示】如果老师问：“能不能修改屏幕上的文字说明？”
  // [English Hint] "Can you change the on-screen text instructions?"
  // Edit the first argument of drawText here.
  // Example: Change "Cinematic Flyover" to "Camera Demo".
  drawText("[ - / = ]        Rail Retract / Extend", tx, ty, font);
  ty -= 25;
  drawText("[ [ / ] ]        Rail Slider Left / Right", tx, ty, font);
  ty -= 25;
  drawText("", tx, ty, font);
  ty -= 10; // Spacer
  drawText("[TAB]            Switch Active Arm", tx, ty, font);
  ty -= 25;
  drawText("[I / K]          Arm Shoulder Pitch", tx, ty, font);
  ty -= 25;
  drawText("[J / L]          Arm Shoulder Yaw", tx, ty, font);
  ty -= 25;
  drawText("[ARROW KEYS]     Robot Drive", tx, ty, font);

  // --- C. STATUS BAR (Bottom) ---
  // Bar BG
  glColor4f(0.0f, 0.05f, 0.15f, 0.9f); // Darker Blue
  glBegin(GL_QUADS);
  glVertex2i(0, 0);
  glVertex2i(SCR_WIDTH, 0);
  glVertex2i(SCR_WIDTH, 40);
  glVertex2i(0, 40);
  glEnd();

  char buf[128];
  int barY = 14;

  // 1. Position
  sprintf(buf, "POS : X = %.1f, Y = %.1f, Z = %.1f", camera.Position.x,
          camera.Position.y, camera.Position.z);
  glColor3f(0.0f, 1.0f, 0.0f); // Green
  drawText(buf, 20, barY, font);

  // 2. Active Arm
  int armX = 350;
  glColor3f(1.0f, 1.0f, 1.0f);
  drawText("ACTIVE ARM : ", armX, barY, font);

  if (activeArm == 0)
    glColor3f(1.0f, 0.5f, 0.0f); // Orange Highlight
  else
    glColor3f(0.3f, 0.3f, 0.3f); // Dim
  drawText("ARM A", armX + 100, barY, GLUT_BITMAP_HELVETICA_18);

  glColor3f(1.0f, 1.0f, 1.0f);
  drawText(" | ", armX + 160, barY, font);

  if (activeArm == 1)
    glColor3f(1.0f, 0.5f, 0.0f); // Orange Highlight
  else
    glColor3f(0.3f, 0.3f, 0.3f); // Dim
  drawText("ARM B", armX + 180, barY, GLUT_BITMAP_HELVETICA_18);

  // 3. Mode
  glColor3f(1.0f, 1.0f, 0.0f); // Yellow
  drawText("MODE : OPERATION", 700, barY, font);

  // 4. FPS
  int fps = (deltaTime > 0) ? (int)(1.0f / deltaTime) : 0;
  sprintf(buf, "FPS : %d", fps);
  glColor3f(0.6f, 0.6f, 0.6f);
  drawText(buf, SCR_WIDTH - 100, barY, font);

  // --- PAUSE OVERLAY ---
  if (isPaused) {
    // Dark Overlay
    glColor4f(0.0f, 0.0f, 0.0f, 0.7f);
    glBegin(GL_QUADS);
    glVertex2i(0, 0);
    glVertex2i(SCR_WIDTH, 0);
    glVertex2i(SCR_WIDTH, SCR_HEIGHT);
    glVertex2i(0, SCR_HEIGHT);
    glEnd();

    // Text
    glColor3f(0.0f, 1.0f, 1.0f); // Cyan
    const char *msg1 = "=== SIMULATION PAUSED ===";
    const char *msg2 = "Press [P] to Resume";

    // Center approx
    int cx = SCR_WIDTH / 2 - 120;
    int cy = SCR_HEIGHT / 2;
    drawText(msg1, cx, cy, GLUT_BITMAP_TIMES_ROMAN_24);
    drawText(msg2, cx + 20, cy - 30, GLUT_BITMAP_HELVETICA_18);
  }

  // Restore State
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);
  glPopMatrix();

  glPopAttrib();
  // —— RESTORE ——
  glPopAttrib();

  glDepthMask(GL_TRUE);
  glEnable(GL_DEPTH_TEST);

  glMatrixMode(GL_PROJECTION);
  glPopMatrix();

  glMatrixMode(GL_MODELVIEW);
  glPopMatrix();
}

int main() {
  int argc = 0;
  glutInit(&argc, nullptr); // Init GLUT for Fonts
  if (!initializeGraphicsEngine())
    return -1;
  shader = new Shader();
  shader->loadFromString(vertexShaderSource, fragmentShaderSource);
  setupPhysicsWorld();

  // Load Textures
  textureWood = loadTexture(
      "textures/warehouse-floor.png");

  assembleAeroBotUnit(); // Robot
  constructFactoryZone();
  // === BUILD WAREHOUSE SCENE ===
  createWarehouseStructure();

  // Racks (Left and Right Aisles)
  // Left Side (Z+)
  createMetalRack(btVector3(2.5f, 0, 3.5f), btQuaternion(0, 0, 0, 1));
  createMetalRack(btVector3(-2.5f, 0, 3.5f), btQuaternion(0, 0, 0, 1));

  // Right Side (Z-)
  createMetalRack(btVector3(2.5f, 0, -3.5f), btQuaternion(0, 0, 0, 1));
  createMetalRack(btVector3(-2.5f, 0, -3.5f), btQuaternion(0, 0, 0, 1));

  // Crates (Interactive Cargo)
  // 1. Easy Floor Targets (moved off center to prevent blocking start)
  createCrate(btVector3(3.0f, 0.2f, 1.0f));
  createCrate(btVector3(4.0f, 0.2f, -1.0f));
  createCrate(btVector3(3.5f, 0.2f, 0.8f));

  // 2. Mid Shelf (Requires precise Arm Pitch) (Y ~ 1.7m)
  createCrate(btVector3(2.5f, 1.7f, 3.5f));   // Left Rack 1
  createCrate(btVector3(-2.5f, 1.7f, -3.5f)); // Right Rack 2

  // 3. Top Shelf (Requires Lift + Full Arm Extension) (Y ~ 3.2m)
  // Lift goes up 0.5m. Arm reaches up ~0.9m. 1.5 start. Total ~2.9-3.0m?
  // It might be tight. Let's put it on edge.
  createCrate(btVector3(2.5f, 3.2f, -3.5f));

  // === NEW PROPS ===
  // Cup on floor
  // Teapot on shelf
  // Tool block on floor

  // === NEW GLUT INTERACTIVE PROPS ===
  createGlutCube(btVector3(3.8f, 0.3f, -1.5f));
  createGlutSphere(btVector3(3.5f, 0.3f, 2.0f));
  createGlutCone(btVector3(2.8f, 0.3f, -2.0f));
  createGlutTorus(btVector3(4.2f, 0.3f, 1.0f));

  // --- ADDITIONAL INDUSTRIAL PROPS (Expanded Variety) ---
  createGlutOilBarrel(btVector3(5.0f, 0.5f, 3.5f));
  createGlutOilBarrel(btVector3(5.0f, 0.5f, 4.2f));
  createGlutOilBarrel(btVector3(5.2f, 0.5f, 3.8f)); // Small cluster

  createGlutIndustrialNut(btVector3(2.5f, 1.0f, 3.5f)); // On shelf
  createGlutIndustrialNut(btVector3(2.3f, 1.0f, 3.7f));

  createGlutCylinder(btVector3(3.5f, 0.3f, -4.0f)); // Generic spare part
  createGlutCylinder(btVector3(3.7f, 0.3f, -4.0f));

  // === MASSIVE PROP EXPANSION (Prop Clouds) ===
  srand((unsigned int)time(NULL)); // Seed for random variation
  // === MANUAL PROP PLACEMENT (No Clusters) ===
  // createPropCloud REMOVED

  // DUMBBELLS
  createGlutDumbbell(btVector3(3.0f, 0.5f, 0.0f));
  createGlutDumbbell(btVector3(4.0f, 0.5f, -2.0f));
  createGlutDumbbell(btVector3(-1.5f, 0.5f, 1.5f));

  // BRICKS
  createGlutBrick(btVector3(2.0f, 0.5f, 3.0f));
  createGlutBrick(btVector3(2.2f, 0.5f, 3.2f));
  createGlutBrick(btVector3(-2.0f, 0.5f, 1.0f));
  createGlutBrick(btVector3(1.5f, 1.5f, -3.5f)); // On shelf

  while (!glfwWindowShouldClose(window)) {
    float currentFrame = (float)glfwGetTime();
    deltaTime = currentFrame - lastFrame;
    lastFrame = currentFrame;

    handleUserControls(window);

    if (!isPaused) {
      // CONTROL: Direct Velocity for Omni/Mecanum Feel
      float currentY = gTrunkBody->getLinearVelocity().y();
      btVector3 linVel(0, currentY, 0);
      btVector3 angVel(0, 0, 0);
      float speed = 2.0f;
      float rotSpeed = 3.0f; // Increased Turn Speed 1.0 -> 3.0

      // Omni-Directional Input
      float xVel = 0; // Fwd/Back
      float zVel = 0; // Strafe

      if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
        xVel = speed;
      if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
        xVel = -speed;

      // TURN Left/Right instead of Strafe
      if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)
        angVel.setY(rotSpeed);
      if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS)
        angVel.setY(-rotSpeed);

      // Rotation (Z/X also kept for convenience or redundant)
      if (glfwGetKey(window, GLFW_KEY_Z) == GLFW_PRESS)
        angVel.setY(rotSpeed);
      if (glfwGetKey(window, GLFW_KEY_X) == GLFW_PRESS)
        angVel.setY(-rotSpeed);

      // Apply Velocity
      gTrunkBody->activate(true);

      // Transform Local Velocity to World Velocity
      btTransform chassisTrans;
      gTrunkBody->getMotionState()->getWorldTransform(chassisTrans);
      btQuaternion rot = chassisTrans.getRotation();

      // Rotate local (xVel, 0, zVel) by chassis rotation
      btVector3 worldDir = quatRotate(rot, btVector3(xVel, 0, zVel));
      worldDir.setY(currentY); // Restore Gravity

      gTrunkBody->setLinearVelocity(worldDir);
      gTrunkBody->setAngularVelocity(angVel);

      // PHYSICS STEP

      // [MAGNET LOGIC - MULTI CRATE]
      if (activeArm < gWristBodies.size()) {
        btRigidBody *wrist = gWristBodies[activeArm];

        // If NOT holding anything, check for closest crate to grab
        if (!gMagnetConstraint && gripperClosed[activeArm]) {
          btRigidBody *targetCrate = nullptr;
          float minDiff = 0.3f; // Activation Dist

          for (btRigidBody *crate : gCrates) {
            float dist = (wrist->getWorldTransform().getOrigin() -
                          crate->getWorldTransform().getOrigin())
                             .length();

            if (dist < 0.25f && gripperClosed[activeArm]) {
              btVector3 pA = wrist->getCenterOfMassTransform().inverse() *
                             crate->getCenterOfMassPosition();

              btVector3 pB(0, 0, 0);

              gMagnetConstraint =
                  new btPoint2PointConstraint(*wrist, *crate, pA, pB);

              dynamicsWorld->addConstraint(gMagnetConstraint, true);
              break; // ⚠️ Grab only one at a time
            }
          }

          if (targetCrate) {
            btVector3 pivotInA = wrist->getCenterOfMassTransform().inverse() *
                                 targetCrate->getCenterOfMassPosition();
            btVector3 pivotInB = btVector3(0, 0, 0);
            gMagnetConstraint = new btPoint2PointConstraint(
                *wrist, *targetCrate, pivotInA, pivotInB);
            dynamicsWorld->addConstraint(gMagnetConstraint, true);
          }
        }

        // If Holding, Check for Release
        if (gMagnetConstraint && !gripperClosed[activeArm]) {
          dynamicsWorld->removeConstraint(gMagnetConstraint);
          delete gMagnetConstraint;
          gMagnetConstraint = nullptr;
        }
      }

      dynamicsWorld->stepSimulation(deltaTime, 10);
      // ===================================================
      // === LIFT MOTOR DRIVE (R / F) =======================
      // ===================================================
      if (lift6dof) {
        auto *motor = lift6dof->getTranslationalLimitMotor();

        float currentY = lift6dof->getCalculatedTransformB().getOrigin().getY();

        float error = liftTargetPos - currentY;

        motor->m_enableMotor[1] = true;
        motor->m_targetVelocity[1] = error * 3.0f; // Speed Control
        motor->m_maxMotorForce[1] = 3000.0f;       // Force Enough to Push
      }

      // ===================================================
      // === DOOR SEQUENCE REMOVED (Physical Interaction) ==
      // ===================================================

      // CONTROL LOOP: Update Joints
      for (auto &joint : robotJoints) {
        if (joint.legIndex >= 0) { // WHEELS
                                   // Spin visuals
          float wheelSpin = (xVel != 0 || zVel != 0) ? 15.0f : 0.0f;
          if (xVel < 0)
            wheelSpin = -15.0f;
          joint.hinge->enableAngularMotor(true, wheelSpin, 10.0f);

        } else if (joint.armIndex >= 0) { // ARMS
          int idx = joint.armIndex;
          float target = 0;

          if (joint.name == "arm_yaw") {
            target = armShoulderYawVal[idx];
          }
          if (joint.name == "arm_shoulder")
            target = armShoulderPitchVal[idx];
          if (joint.name == "arm_elbow")
            target = armElbowPitchVal[idx];
          if (joint.name == "grip_left")
            target = gripperClosed[idx] ? 0.2f
                                        : -0.2f; // Closed=II(0.0), Open=V(0.5)
          if (joint.name == "grip_right")
            target = gripperClosed[idx] ? -0.2f
                                        : 0.2f; // Closed=II(0.0), Open=V(-0.5)

          if (joint.name.find("gripper") != std::string::npos) {
            joint.hinge->enableAngularMotor(
                true, (target - joint.hinge->getHingeAngle()) * 20.0f,
                joint.maxMotorImpulse);

          } else {
            float angle = joint.hinge->getHingeAngle();
            float lower = joint.hinge->getLowerLimit();
            float upper = joint.hinge->getUpperLimit();
            float error = target - angle;
            float vel = error * joint.kp;

            // Prevent Motor Windup at Limits
            // If at limit and converting user input into force against the
            // wall, stop it.
            float epsilon = 0.05f; // Buffer

            if (angle <= lower + epsilon && vel < 0) {
              vel = 0.0f;
            } else if (angle >= upper - epsilon && vel > 0) {
              vel = 0.0f;
            }

            joint.hinge->enableAngularMotor(true, vel, joint.maxMotorImpulse);
          }
        }
      }

      // Lift Control (6DoF Motor)
      if (lift6dof) {
        // Get Current Y Position (Axis 1)
        float currentY = lift6dof->getRelativePivotPosition(1);
        float error = liftTargetPos - currentY;

        // Drive Motor
        auto *linMotor = lift6dof->getTranslationalLimitMotor();
        linMotor->m_enableMotor[1] = true;
        linMotor->m_maxMotorForce[1] = 800.0f;
        // Invert sign: Positive Feedback was causing runaway.
        // Now using Negative Feedback to stabilize.
        linMotor->m_targetVelocity[1] = -error * 5.0f;
      }

      // Rail Control
      if (railSlider) {
        // Dynamic Limits based on Extension
        float limit = railExtState ? 1.8f : 0.6f;
        railSlider->setLowerLinLimit(-limit);
        railSlider->setUpperLinLimit(limit);

        float railPos = railSlider->getLinearPos();
        float error = railTargetPos - railPos;
        // Proportional Control for Smooth Slide
        railSlider->setTargetLinMotorVelocity(error * 2.0f);
      }

      // Extension Rails Logic
      if (railExtL && railExtR) {
        float targetExt =
            railExtState ? -0.6f : 0.0f; // Left Ext Logic (Check Axis)

        if (railExtState) {
          // Extend
          railExtL->setLowerLinLimit(-0.6f);
          railExtL->setUpperLinLimit(0.0f);
          railExtL->setTargetLinMotorVelocity(-1.0f); // Push out (Left)

          railExtR->setLowerLinLimit(0.0f);
          railExtR->setUpperLinLimit(0.6f);
          railExtR->setTargetLinMotorVelocity(1.0f); // Push out (Right)
        } else {
          // Retract
          railExtL->setTargetLinMotorVelocity(1.0f);  // Pull in
          railExtR->setTargetLinMotorVelocity(-1.0f); // Pull in
          // Logic: Motor pushes against limit 0.0
        }
      }
    }

    // BEZIER CAMERA UPDATE
    if (bezierActive) {
      bezierTime += deltaTime * 0.5f; // Duration approx 2.0s
      // 【中文提示】如果老师问：“能不能让飞行速度变快/变慢？”
      // [English Hint] "Can you make the camera fly slower/faster?"
      // Modify the 0.5f above.
      // 0.5f = 2 seconds to complete (1.0 / 0.5).
      // 0.2f = 5 seconds.
      // 1.0f = 1 second.
      if (bezierTime >= 1.0f) {
        bezierTime = 1.0f;
        bezierActive = false;
      }

      // Update Position
      camera.Position = cubicBezier(bP0, bP1, bP2, bP3, bezierTime);

      // Optional: Look at Center (Simple LookAt Logic)
      camera.Front = glm::normalize(glm::vec3(0, 0.5f, 0) - camera.Position);
      // We really should update Right/Up but 'camera.updateCameraVectors()' is
      // private. Luckily GetViewMatrix() uses Position, Front, Up. We must
      // ensure Up is valid. WorldUp is (0,1,0).
      camera.Right = glm::normalize(glm::cross(camera.Front, camera.WorldUp));
      camera.Up = glm::normalize(glm::cross(camera.Right, camera.Front));
    }

    displaySimulationFrame();
    renderHeadsUpDisplay(); // Draw Overlay
    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  glfwTerminate();
  return 0;
}