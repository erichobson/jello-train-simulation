#pragma once

#include "PhysicsPoint.h"
#include "ofMain.h"
#include "ofMesh.h"

/**
 * @brief Represents a spring connection between two particles in the jello
 * simulation.
 */
struct Spring {
    int particleA;
    int particleB;

    // The natural length of the spring when no force is applied
    float restLength;

    // The stiffness constant (k) for Hooke's Law (F = -kX)
    float springConstant = 150.0f;

    // Constructor to initialize spring properties
    Spring(int a, int b, float len)
        : particleA(a), particleB(b), restLength(len) {}
};

/**
 * @brief The main application class
 */
class ofApp : public ofBaseApp {
   public:
    void setup() override;
    void update() override;
    void draw() override;
    void exit() override;

    void keyPressed(int key) override;
    void keyReleased(int key) override;
    void mouseMoved(int x, int y) override;
    void mouseDragged(int x, int y, int button) override;
    void mousePressed(int x, int y, int button) override;
    void mouseReleased(int x, int y, int button) override;
    void mouseScrolled(int x, int y, float scrollX, float scrollY) override;
    void mouseEntered(int x, int y) override;
    void mouseExited(int x, int y) override;
    void windowResized(int w, int h) override;
    void dragEvent(ofDragInfo dragInfo) override;
    void gotMessage(ofMessage msg) override;

   private:
    ofEasyCam camera;
    ofLight light;

    // Train
    PhysicsPoint trainCar;
    float trainWidth = 60.0f;
    float trainHeight = 5.0f;
    float trainDepth = 50.0f;

    // Terrain
    ofPolyline terrainLine;
    float terrainScale = 0.01f;
    float terrainHeight = 20.0f;
    float terrainOffset = 100.0f;

    // Pyhsics Constants
    glm::vec3 gravity = glm::vec3(0, -98.0f, 0);
    float pushForce = 100.0f;
    bool pushingLeft = false;
    bool pushingRight = false;

    // Jello
    std::vector<PhysicsPoint> jelloParticles;
    std::vector<Spring> springs;
    float gridSpacing = 8.0f;
    float jelloRadius = 0.55f;
    int gridX = 5;
    int gridY = 5;
    int gridZ = 5;

    // Jello Mesh
    ofMesh jelloMesh;
    bool drawJelloMesh = true;

    // Damping factor applied to particle velocities
    float damping = 0.98f;

    float getTerrainHeight(float x);
    glm::vec3 getTerrainNormal(float x);
    void updateTrain(float dt);
    void createJelloGrid();
    void updateJello(float dt);
    void drawJello();
    void shakeJello();
    int getParticleIndex(int x, int y, int z);
    void computeJelloNormals();
};
