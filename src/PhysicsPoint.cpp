#include "PhysicsPoint.h"

/**
 * @brief Constructor for the PhysicsPoint class.
 * @param pos Initial position of the point.
 * @param m Mass of the point.
 * @param size Size (radius) of the point for drawing a sphere.
 */
PhysicsPoint::PhysicsPoint(glm::vec3 pos, float m, float size)
    : position(pos),
      velocity(0, 0, 0),
      acceleration(0, 0, 0),
      mass(m),
      size(size),
      forceAccumulator(0, 0, 0) {}

/**
 * @brief Applies a force to the physics point.
 * The force is accumulated and will be used in the next integration step.
 * @param force The force vector to apply.
 */
void PhysicsPoint::applyForce(const glm::vec3& force) {
    forceAccumulator += force;
}

/**
 * @brief Integrates the point's physics using Euler integration.
 * Updates velocity and position based on accumulated forces and delta time.
 * @param dt The time step (delta time) for integration.
 */
void PhysicsPoint::integrate(float dt) {
    // F = ma => a = F/m
    acceleration = forceAccumulator / mass;

    // Update velocity
    velocity += acceleration * dt;

    // Update position
    position += velocity * dt;
}

/**
 * @brief Clears all accumulated forces
 */
void PhysicsPoint::clearForces() { forceAccumulator = glm::vec3(0, 0, 0); }

/**
 * @brief Draws the physics point as a sphere.
 */
void PhysicsPoint::draw() {
    ofPushStyle();
    ofSetColor(100, 150, 255);
    ofDrawSphere(position, size);
    ofPopStyle();
}

/**
 * @brief Draws the physics point as a box.
 * This method is specifically augmented for drawing the train flatcar.
 * @param width The width of the box.
 * @param height The height of the box.
 * @param depth The depth of the box.
 */
void PhysicsPoint::drawBox(float width, float height, float depth) {
    ofPushMatrix();
    ofPushStyle();

    // Move the drawing origin to the point's position
    ofTranslate(position);

    // Brown colour for train
    ofSetColor(120, 80, 40);

    // Draw the box centered at the current origin
    ofDrawBox(0, 0, 0, width, height, depth);

    ofPopStyle();
    ofPopMatrix();
}

/**
 * @brief Sets the position of the physics point.
 * @param pos The new position vector.
 */
void PhysicsPoint::setPosition(const glm::vec3& pos) { position = pos; }

/**
 * @brief Sets the velocity of the physics point.
 * @param vel The new velocity vector.
 */
void PhysicsPoint::setVelocity(const glm::vec3& vel) { velocity = vel; }
