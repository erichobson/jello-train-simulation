#pragma once

#include "ofMain.h"

/**
 * @brief Represents a single point in a physics simulation with mass, position,
 *        velocity, and force accumulation.
 */
class PhysicsPoint {
   public:
    PhysicsPoint(glm::vec3 pos = glm::vec3(0, 0, 0), float m = 1.0f,
                 float sz = 1.0f);

    // Physics Properties
    glm::vec3 position;
    glm::vec3 velocity;
    glm::vec3 acceleration;
    float mass;
    float size;
    glm::vec3 forceAccumulator;

    void applyForce(const glm::vec3& force);
    void integrate(float dt);
    void clearForces();
    void draw();
    void drawBox(float width, float height, float depth);
    void setPosition(const glm::vec3& pos);
    void setVelocity(const glm::vec3& vel);
};
