#pragma once  //means this file is only included once in a single compilation

#include <stdint.h> // provides fixed-width integer types like uint8_t(unsigned 8-bit integer) and uint16_t(unsigned 16-bit integer) etc.

// Maximum number of movements that can be stored in one navigation plan.
constexpr uint8_t MAX_NAVIGATION_MOVEMENTS = 32;

// A two-dimensional position in the navigation coordinate system.
struct NavigationPoint
{
    float x;
    float y;
};

// One movement stored as a displacement vector in the navigation coordinate
// system. The vector components are measured in centimetres.
struct NavigationMovement
{
    float x;
    float y;
};

class NavigationRepository
{
public:
    // Sets the complete navigation state.
    void updateValues(
        NavigationPoint origin,
        NavigationPoint target,
        NavigationPoint currentPosition,
        float currentOrientation);

    // Sets the point that the navigation system should move toward.
    void setTarget(NavigationPoint target);

    // Updates the orientation measured by the navigation system or a sensor.
    void updateOrientation(float orientation);

    // Records measured robot-relative movement. x is forward/backward motion
    // and y is sideways motion. The repository converts it to world
    // coordinates using the current orientation.
    bool recordMovement(float forward, float sideways);

    // Removes all movements from the navigation plan.
    void clearMovements();

    NavigationPoint getOrigin() const;
    NavigationPoint getTarget() const;
    NavigationPoint getCurrentPosition() const;
    float getCurrentOrientation() const;

    // Returns the movement vectors in the order in which they were added.
    const NavigationMovement* getMovements() const;

    // Returns the number of movements currently stored.
    uint8_t getMovementCount() const;

    // Returns the direction from the current position to the target in degrees.
    float getTargetOrientation() const;

    // Returns the shortest turn from the current orientation to the target.
    float getTurnToTarget() const;

private:
    NavigationPoint origin = {0.0f, 0.0f};  // The starting point of the navigation plan.
    NavigationPoint target = {0.0f, 0.0f};  // The destination point of the navigation plan.
    NavigationPoint currentPosition = {0.0f, 0.0f};  // The current expected position of the robot in the navigation coordinate system.
    float currentOrientation = 0.0f;  // The current orientation in degrees.
    NavigationMovement movements[MAX_NAVIGATION_MOVEMENTS];
    uint8_t movementCount = 0;
};

// Shared repository used by the navigation system.
extern NavigationRepository navigationRepository;
