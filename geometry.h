#ifndef GEOMETRY_H_
#define GEOMETRY_H_
#endif /* GEOMETRY_H_ */
#pragma once

typedef struct {
    float x;
    float y;
} Point;
typedef struct {
    Point point1;
    Point point2;
    float distance;
    float angle;
    Point differentials;
} Line;

typedef struct {
    Point pos;
    float angle;
} State;

void updateLine(Line* line);
Line line_from_points(Point p1, Point p2);
Point middle_point(Line* line);
void pos_transform(Point* point, State* state);
Point point_from_polar(float distance, float angle);
Line line_from_polar(float distance, float angle);
Line perpendicular_bisector(Line* line, float length);
