#include "ofApp.h"

#include "ofGraphicsConstants.h"
#include "ofLight.h"

//--------------------------------------------------------------
void ofApp::setup() {
    // Setup camera
    ofSetFrameRate(60);
    ofEnableDepthTest();
    camera.setDistance(150);

    // Setup light
    light.setup();
    light.setPosition(200, 300, 100);
    light.setDiffuseColor(ofFloatColor(1.0, 1.0, 1.0));
    light.setAmbientColor(ofFloatColor(0.4, 0.4, 0.4));
    light.enable();

    // Initialize the train
    trainCar = PhysicsPoint(glm::vec3(0, 0, 0), 10.0f, 1.0f);

    // Position the train
    float initialTerrainY = getTerrainHeight(trainCar.position.x);
    trainCar.position.y = initialTerrainY + trainHeight / 2.0f;

    // Create the jello grid
    createJelloGrid();
}

//--------------------------------------------------------------
void ofApp::update() {
    // Get the elapsed time since last frame
    float dt = ofGetLastFrameTime();
    // Clamp delta time to prevent large physics jumps
    dt = ofClamp(dt, 0.0f, 0.033f);

    // Use multiple sub-steps to improve stability
    int steps = 12;
    float subDt = dt / steps;
    for (int i = 0; i < steps; ++i) {
        updateTrain(subDt);
        updateJello(subDt);
    }

    // Calculate target point for camera
    glm::vec3 jelloMidHeightOffset =
        glm::vec3(0, trainHeight / 2.0f + (gridY * gridSpacing / 2.0f), 0);
    glm::vec3 targetPoint = trainCar.position + jelloMidHeightOffset;

    glm::vec3 cameraOffset = glm::vec3(0, 50, 150);
    glm::vec3 cameraPosition = targetPoint + cameraOffset;

    // Update the camera position
    camera.setPosition(cameraPosition);
    camera.setTarget(targetPoint);
    camera.lookAt(targetPoint, glm::vec3(0, 1, 0));
}

//--------------------------------------------------------------
void ofApp::draw() {
    // Set background colour
    ofBackground(50);
    camera.begin();

    ofEnableLighting();
    light.enable();

    // Clear previous lines
    terrainLine.clear();

    // Calculate line distance left and right of train
    float terrainStart = trainCar.position.x - 200;
    float terrainEnd = trainCar.position.x + 200;
    for (float x = terrainStart; x <= terrainEnd; x += 2.0f) {
        float y = getTerrainHeight(x);
        terrainLine.addVertex(x, y, 0);
    }

    // Draw the terrain
    ofPushStyle();
    ofSetColor(200, 200, 200);
    ofSetLineWidth(3);
    terrainLine.draw();
    ofPopStyle();

    // Draw the train
    trainCar.drawBox(trainWidth, trainHeight, trainDepth);

    // Draw the jello
    drawJello();

    light.disable();
    ofDisableLighting();
    camera.end();

    // Draw UI
    ofPushStyle();
    ofSetColor(255);
    std::stringstream ss;
    ss << "Left/Right Arrow: Push Train" << std::endl;
    ss << "SPACE: Shake Jello" << std::endl;
    ss << "M: Toggle Mesh" << std::endl;
    ofDrawBitmapString(ss.str(), 20, 20);
    ofPopStyle();
}

//--------------------------------------------------------------
/**
 * @brief Calculates the terrain height at a given X-coordinate.
 * @param x The X-coordinate for which to get the terrain height.
 * @return The Y-coordinate (height) of the terrain at X.
 */
float ofApp::getTerrainHeight(float x) {
    return ofNoise(x * terrainScale) * terrainHeight + terrainOffset;
}

//--------------------------------------------------------------
/**
 * @brief Estimates the terrain's normal vector at a given X-coordinate
 * @param x The X-coordinate at which to estimate the normal.
 * @return A normalized glm::vec3 representing the terrain normal.
 */
glm::vec3 ofApp::getTerrainNormal(float x) {
    // Use small epsilon to calculate the slope
    float e = 0.5f;
    float heightAtX = getTerrainHeight(x);
    float heightAtXPlusE = getTerrainHeight(x + e);

    // Create slope vector
    glm::vec3 slopeVec(e, heightAtXPlusE - heightAtX, 0);

    // Normal is perpendicular to slope
    glm::vec3 normal(-slopeVec.y, slopeVec.x, 0);

    // Return normalized vector
    return glm::normalize(normal);
}

//--------------------------------------------------------------
/**
 * @brief Updates the train's physics and its position on the terrain
 * @param dt The delta time for integration.
 */
void ofApp::updateTrain(float dt) {
    trainCar.clearForces();
    trainCar.applyForce(gravity * trainCar.mass);

    // Apply user input forces
    if (pushingLeft) {
        trainCar.applyForce(glm::vec3(-pushForce, 0, 0));
    }
    if (pushingRight) {
        trainCar.applyForce(glm::vec3(pushForce, 0, 0));
    }

    // Get terrain normal at current X position
    glm::vec3 terrainNormal = getTerrainNormal(trainCar.position.x);

    // Calculate the component of gravity perpendicular to terrain surface
    float gravityDotNormal = glm::dot(gravity * trainCar.mass, terrainNormal);
    glm::vec3 normalForce = terrainNormal * (-gravityDotNormal);

    // Calculate perpendicular component of push forces
    glm::vec3 pushVec(0, 0, 0);
    if (pushingLeft) {
        pushVec += glm::vec3(-pushForce, 0, 0);
    }
    if (pushingRight) {
        pushVec += glm::vec3(pushForce, 0, 0);
    }

    float pushDotNormal = glm::dot(pushVec, terrainNormal);
    glm::vec3 pushNormalForce = terrainNormal * (-pushDotNormal);

    // Apply normal forces to keep train on ground
    trainCar.applyForce(normalForce);
    trainCar.applyForce(pushNormalForce);

    // Integrate
    trainCar.integrate(dt);

    // Constrain train to terrain height
    float terrainY = getTerrainHeight(trainCar.position.x);
    trainCar.position.y = terrainY + trainHeight / 2.0f;

    // Zero out any vertical velocity
    trainCar.velocity.y = 0;

    // Update jello base layer to follow train
    float jelloParticleRadius = gridSpacing * jelloRadius;
    for (int ix = 0; ix < gridX; ix++) {
        for (int iz = 0; iz < gridZ; iz++) {
            // Only use particles in bottom layer
            int idx = getParticleIndex(ix, 0, iz);

            // Calculate offset from train center
            float offsetX = (ix - (gridX - 1) / 2.0f) * gridSpacing;
            float offsetZ = (iz - (gridZ - 1) / 2.0f) * gridSpacing;

            // Position the base jello particle
            jelloParticles[idx].position =
                trainCar.position +
                glm::vec3(offsetX, trainHeight / 2.0f + jelloParticleRadius,
                          offsetZ);

            // Inherit the train's velocity
            jelloParticles[idx].velocity = trainCar.velocity;
        }
    }
}

//--------------------------------------------------------------
/**
 * @brief Initializes the 3D grid of jello particles and their spring
 * connections.
 */
void ofApp::createJelloGrid() {
    jelloParticles.clear();
    springs.clear();
    jelloMesh.clear();

    // Define radius for jello particle
    float jelloParticleRadius = gridSpacing * jelloRadius;

    // Create particles
    for (int iy = 0; iy < gridY; iy++) {
        for (int ix = 0; ix < gridX; ix++) {
            for (int iz = 0; iz < gridZ; iz++) {
                // Calculate local X and Z coordinates relative to grid center
                float x = (ix - (gridX - 1) / 2.0f) * gridSpacing;
                float z = (iz - (gridZ - 1) / 2.0f) * gridSpacing;

                // Calculate the local Y coordinate
                // Lowest layer (iy=0) positioned on top of train (trainHeight
                // / 2.0f) plus particle radius. Subsequent layers are spaced by
                // gridSpacing
                float y =
                    trainHeight / 2.0f + jelloParticleRadius + iy * gridSpacing;

                // Combine with train position to get global initial position
                glm::vec3 pos = trainCar.position + glm::vec3(x, y, z);

                // Add particle to the vector
                jelloParticles.push_back(
                    PhysicsPoint(pos, 1.0f, jelloParticleRadius));
                jelloMesh.addVertex(pos);
            }
        }
    }

    // Set the mesh mode to triangles
    jelloMesh.setMode(OF_PRIMITIVE_TRIANGLES);

    // Bottom face (iy = 0, Normal: -Y)
    for (int ix = 0; ix < gridX - 1; ix++) {
        for (int iz = 0; iz < gridZ - 1; iz++) {
            // P0 = (ix, 0, iz)
            // P1 = (ix+1, 0, iz)
            // P2 = (ix, 0, iz+1)
            // P3 = (ix+1, 0, iz+1)

            // Triangle 1: P0, P2, P1 (CCW when viewed from below)
            jelloMesh.addIndex(getParticleIndex(ix, 0, iz));
            jelloMesh.addIndex(getParticleIndex(ix, 0, iz + 1));
            jelloMesh.addIndex(getParticleIndex(ix + 1, 0, iz));

            // Triangle 2: P1, P2, P3 (CCW when viewed from below)
            jelloMesh.addIndex(getParticleIndex(ix + 1, 0, iz));
            jelloMesh.addIndex(getParticleIndex(ix, 0, iz + 1));
            jelloMesh.addIndex(getParticleIndex(ix + 1, 0, iz + 1));
        }
    }

    // Top face (iy = gridY - 1, Normal: +Y)
    for (int ix = 0; ix < gridX - 1; ix++) {
        for (int iz = 0; iz < gridZ - 1; iz++) {
            // P0 = (ix, gy-1, iz)
            // P1 = (ix+1, gy-1, iz)
            // P2 = (ix, gy-1, iz+1)
            // P3 = (ix+1, gy-1, iz+1)

            // Triangle 1: P0, P1, P2 (CCW when viewed from above)
            jelloMesh.addIndex(getParticleIndex(ix, gridY - 1, iz));
            jelloMesh.addIndex(getParticleIndex(ix + 1, gridY - 1, iz));
            jelloMesh.addIndex(getParticleIndex(ix, gridY - 1, iz + 1));

            // Triangle 2: P1, P3, P2 (CCW when viewed from above)
            jelloMesh.addIndex(getParticleIndex(ix + 1, gridY - 1, iz));
            jelloMesh.addIndex(getParticleIndex(ix + 1, gridY - 1, iz + 1));
            jelloMesh.addIndex(getParticleIndex(ix, gridY - 1, iz + 1));
        }
    }

    // Front face (iz = 0, Normal: -Z)
    for (int ix = 0; ix < gridX - 1; ix++) {
        for (int iy = 0; iy < gridY - 1; iy++) {
            // P0 = (ix, iy, 0)
            // P1 = (ix+1, iy, 0)
            // P2 = (ix, iy+1, 0)
            // P3 = (ix+1, iy+1, 0)

            // Triangle 1: P0, P2, P1 (CCW when viewed from front)
            jelloMesh.addIndex(getParticleIndex(ix, iy, 0));
            jelloMesh.addIndex(getParticleIndex(ix, iy + 1, 0));
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy, 0));

            // Triangle 2: P1, P2, P3 (CCW when viewed from front)
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy, 0));
            jelloMesh.addIndex(getParticleIndex(ix, iy + 1, 0));
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy + 1, 0));
        }
    }

    // Back face (iz = gridZ - 1, Normal: +Z)
    for (int ix = 0; ix < gridX - 1; ix++) {
        for (int iy = 0; iy < gridY - 1; iy++) {
            // P0 = (ix, iy, gz-1)
            // P1 = (ix+1, iy, gz-1)
            // P2 = (ix, iy+1, gz-1)
            // P3 = (ix+1, iy+1, gz-1)

            // Triangle 1: P0, P1, P2 (CCW when viewed from back)
            jelloMesh.addIndex(getParticleIndex(ix, iy, gridZ - 1));
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy, gridZ - 1));
            jelloMesh.addIndex(getParticleIndex(ix, iy + 1, gridZ - 1));

            // Triangle 2: P1, P3, P2 (CCW when viewed from back)
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy, gridZ - 1));
            jelloMesh.addIndex(getParticleIndex(ix + 1, iy + 1, gridZ - 1));
            jelloMesh.addIndex(getParticleIndex(ix, iy + 1, gridZ - 1));
        }
    }

    // Left face (ix = 0, Normal: -X)
    for (int iy = 0; iy < gridY - 1; iy++) {
        for (int iz = 0; iz < gridZ - 1; iz++) {
            // P0 = (0, iy, iz)
            // P1 = (0, iy, iz+1)
            // P2 = (0, iy+1, iz)
            // P3 = (0, iy+1, iz+1)

            // Triangle 1: P0, P2, P1 (CCW when viewed from left)
            jelloMesh.addIndex(getParticleIndex(0, iy, iz));
            jelloMesh.addIndex(getParticleIndex(0, iy + 1, iz));
            jelloMesh.addIndex(getParticleIndex(0, iy, iz + 1));

            // Triangle 2: P1, P2, P3 (CCW when viewed from left)
            jelloMesh.addIndex(getParticleIndex(0, iy, iz + 1));
            jelloMesh.addIndex(getParticleIndex(0, iy + 1, iz));
            jelloMesh.addIndex(getParticleIndex(0, iy + 1, iz + 1));
        }
    }

    // Right face (ix = gridX - 1, Normal: +X)
    for (int iy = 0; iy < gridY - 1; iy++) {
        for (int iz = 0; iz < gridZ - 1; iz++) {
            // P0 = (gx-1, iy, iz)
            // P1 = (gx-1, iy, iz+1)
            // P2 = (gx-1, iy+1, iz)
            // P3 = (gx-1, iy+1, iz+1)

            // Triangle 1: P0, P1, P2 (CCW when viewed from right)
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy, iz));
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy, iz + 1));
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy + 1, iz));

            // Triangle 2: P1, P3, P2 (CCW when viewed from right)
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy, iz + 1));
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy + 1, iz + 1));
            jelloMesh.addIndex(getParticleIndex(gridX - 1, iy + 1, iz));
        }
    }

    // Create springs between neighbors
    for (int iy = 0; iy < gridY; iy++) {
        for (int ix = 0; ix < gridX; ix++) {
            for (int iz = 0; iz < gridZ; iz++) {
                // Get 1D index of current particle
                int i = getParticleIndex(ix, iy, iz);

                // Connect to all 26 neighbors
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dx = -1; dx <= 1; dx++) {
                        for (int dz = -1; dz <= 1; dz++) {
                            // Skip connecting self
                            if (dx == 0 && dy == 0 && dz == 0) continue;

                            int nx = ix + dx;  // Neighbour X coordinate
                            int ny = iy + dy;  // Neighbour Y coordinate
                            int nz = iz + dz;  // Neighbour Z coordinate

                            // Check if neighbour coordinates within grid bounds
                            if (nx >= 0 && nx < gridX && ny >= 0 &&
                                ny < gridY && nz >= 0 && nz < gridZ) {
                                int ni = getParticleIndex(nx, ny, nz);

                                // Only create spring if neighbour index is
                                // greater to avoid duplicates
                                if (ni > i) {
                                    // Calculate spring rest length
                                    float length = glm::length(
                                        glm::vec3(dx, dy, dz) * gridSpacing);
                                    springs.push_back(Spring(i, ni, length));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

//--------------------------------------------------------------
/**
 * @brief Updates the jello's physics, including applying gravity, spring
 * forces, damping, and handling collisions with the train car's top surface.
 * @param dt The delta time for integration.
 */
void ofApp::updateJello(float dt) {
    // Clear forces on all particles
    for (auto& particle : jelloParticles) {
        particle.clearForces();
    }

    // Apply gravity to non-base particles (iy = 1 and up)
    for (int iy = 1; iy < gridY; iy++) {
        for (int ix = 0; ix < gridX; ix++) {
            for (int iz = 0; iz < gridZ; iz++) {
                int idx = getParticleIndex(ix, iy, iz);
                jelloParticles[idx].applyForce(gravity *
                                               jelloParticles[idx].mass);
            }
        }
    }

    // Apply spring forces (F = -kX)
    for (const auto& spring : springs) {
        PhysicsPoint& pA = jelloParticles[spring.particleA];
        PhysicsPoint& pB = jelloParticles[spring.particleB];

        // Vector from particle A to particle B
        glm::vec3 delta = pB.position - pA.position;

        // Distance between particles
        float currentLength = glm::length(delta);

        // Avoid division by zero
        if (currentLength > 0.001f) {
            // Normalized direction vertor of the spring
            glm::vec3 direction = delta / currentLength;

            // How much spring is stretched
            float displacement = currentLength - spring.restLength;

            glm::vec3 force;
            // Apply Hooke's Law
            if (displacement < 0) {
                // Spring is compressed
                float compressionStiffnessMultiplier = 50.0f;
                force = direction * (-spring.springConstant * displacement *
                                     compressionStiffnessMultiplier);
            } else {
                // Spring is stretched
                force = direction * (-spring.springConstant * displacement);
            }

            // Apply equal and opposite forces to connected particles
            pA.applyForce(-force);
            pB.applyForce(force);
        }
    }

    // Integrate all non-base particles (iy = 1 and up) to update their velocity
    // and position, apply damping, and handle collision with train
    for (int iy = 1; iy < gridY; iy++) {
        for (int ix = 0; ix < gridX; ix++) {
            for (int iz = 0; iz < gridZ; iz++) {
                int idx = getParticleIndex(ix, iy, iz);
                jelloParticles[idx].integrate(dt);
                jelloParticles[idx].velocity *= damping;

                // Prevent jello particles from falling through train
                float trainTopSurfaceY =
                    trainCar.position.y + trainHeight / 2.0f;
                float particleCollisionY =
                    trainTopSurfaceY + jelloParticles[idx].size;

                if (jelloParticles[idx].position.y < particleCollisionY) {
                    // Snap particle to the collision plane
                    jelloParticles[idx].position.y = particleCollisionY;

                    // Zero out only downward velocity
                    if (jelloParticles[idx].velocity.y < 0) {
                        jelloParticles[idx].velocity.y = 0;
                    }
                }
            }
        }
    }

    // Update mesh vertices with new particle positions
    if (drawJelloMesh) {
        for (int i = 0; i < jelloParticles.size(); ++i) {
            jelloMesh.setVertex(i, jelloParticles[i].position);
        }
        computeJelloNormals();
    }
}

//--------------------------------------------------------------
/**
 * @brief Renders the jello particles by drawing each as a sphere.
 */
void ofApp::drawJello() {
    ofPushStyle();
    if (drawJelloMesh) {
        // Draw the mesh in lime
        ofSetColor(ofColor::lime);
        jelloMesh.draw();
    } else {
        ofNoFill();
        // Draw the spheres in white
        ofSetColor(ofColor::white);
        for (int iy = 0; iy < gridY; iy++) {
            for (int ix = 0; ix < gridX; ix++) {
                for (int iz = 0; iz < gridZ; iz++) {
                    int idx = getParticleIndex(ix, iy, iz);
                    ofDrawSphere(jelloParticles[idx].position,
                                 jelloParticles[idx].size);
                }
            }
        }

        // Draw the springs in grey
        ofSetColor(ofColor::grey);
        for (const auto& spring : springs) {
            ofDrawLine(jelloParticles[spring.particleA].position,
                       jelloParticles[spring.particleB].position);
        }
        ofFill();
    }

    ofPopStyle();
}

//--------------------------------------------------------------
/**
 * @brief Applies a random displacement to the jello particles.
 */
void ofApp::shakeJello() {
    // Skip base layer (iy=0)
    for (int iy = 1; iy < gridY; iy++) {
        for (int ix = 0; ix < gridX; ix++) {
            for (int iz = 0; iz < gridZ; iz++) {
                int idx = getParticleIndex(ix, iy, iz);

                // Generate a small random 3D vector for displacement
                glm::vec3 randomDisplacement(ofRandom(-2, 2), ofRandom(-2, 2),
                                             ofRandom(-2, 2));

                // Directly modify particle's position
                jelloParticles[idx].position += randomDisplacement;
            }
        }
    }
}

//--------------------------------------------------------------
/**
 * @brief Converts 3D grid coordinates (x, y, z) into a 1D index.
 * @param x The X-coordinate in the grid.
 * @param y The Y-coordinate in the grid.
 * @param z The Z-coordinate in the grid.
 * @return The 1D index corresponding to the given 3D coordinates.
 */
int ofApp::getParticleIndex(int x, int y, int z) {
    return y * (gridX * gridZ) + x * gridZ + z;
}

//--------------------------------------------------------------
/**
 * @brief Calculates vertex normals for the jello mesh based on its triangles.
 */
void ofApp::computeJelloNormals() {
    // Resize normals vector to match vertices and initialize to zero
    jelloMesh.getNormals().assign(jelloMesh.getVertices().size(),
                                  glm::vec3(0, 0, 0));

    // Iterate through triangles
    const auto& indices = jelloMesh.getIndices();
    const std::vector<glm::vec3>& vertices = jelloMesh.getVertices();

    for (int i = 0; i < indices.size(); i += 3) {
        // Get the indices of the three vertices forming the triangle
        int i1 = indices[i];
        int i2 = indices[i + 1];
        int i3 = indices[i + 2];

        // Get the vertex positions
        glm::vec3 p1 = vertices[i1];
        glm::vec3 p2 = vertices[i2];
        glm::vec3 p3 = vertices[i3];

        // Calculate two vectors forming two sides of the triangle
        glm::vec3 v1 = p2 - p1;
        glm::vec3 v2 = p3 - p1;

        // Calculate the face normal using the cross product
        glm::vec3 normal = glm::normalize(glm::cross(v1, v2));

        // Add the face normal to the normals of its three vertices
        jelloMesh.getNormals()[i1] += normal;
        jelloMesh.getNormals()[i2] += normal;
        jelloMesh.getNormals()[i3] += normal;
    }

    // Normalize all vertex normals
    for (int i = 0; i < jelloMesh.getNormals().size(); ++i) {
        if (glm::length(jelloMesh.getNormals()[i]) > 0) {
            jelloMesh.getNormals()[i] =
                glm::normalize(jelloMesh.getNormals()[i]);
        }
    }
}

//--------------------------------------------------------------
void ofApp::exit() {}

//--------------------------------------------------------------
void ofApp::keyPressed(int key) {
    if (key == 'm' || key == 'M') {
        drawJelloMesh = !drawJelloMesh;
    }
    if (key == OF_KEY_LEFT) {
        pushingLeft = true;
    }
    if (key == OF_KEY_RIGHT) {
        pushingRight = true;
    }
    if (key == ' ') {
        shakeJello();
    }
}

//--------------------------------------------------------------
void ofApp::keyReleased(int key) {
    if (key == OF_KEY_LEFT) {
        pushingLeft = false;
    }
    if (key == OF_KEY_RIGHT) {
        pushingRight = false;
    }
}

//--------------------------------------------------------------
void ofApp::mouseMoved(int x, int y) {}

//--------------------------------------------------------------
void ofApp::mouseDragged(int x, int y, int button) {}

//--------------------------------------------------------------
void ofApp::mousePressed(int x, int y, int button) {}

//--------------------------------------------------------------
void ofApp::mouseReleased(int x, int y, int button) {}

//--------------------------------------------------------------
void ofApp::mouseScrolled(int x, int y, float scrollX, float scrollY) {}

//--------------------------------------------------------------
void ofApp::mouseEntered(int x, int y) {}

//--------------------------------------------------------------
void ofApp::mouseExited(int x, int y) {}

//--------------------------------------------------------------
void ofApp::windowResized(int w, int h) {}

//--------------------------------------------------------------
void ofApp::gotMessage(ofMessage msg) {}

//--------------------------------------------------------------
void ofApp::dragEvent(ofDragInfo dragInfo) {}
