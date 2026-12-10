#pragma once

typedef struct {
    float angle;
    float distance;
    float finalAngle;
    bool valid;
} ReturnPathResult;

ReturnPathResult calculateReturnPathResult(float distance, float rotation, float remainingDistance);