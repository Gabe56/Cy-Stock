#include <math.h>
#include "geometry.h"

void updateLine(Line* line) {
    line->distance = sqrt(pow(line->point2.x - line->point1.x, 2) + pow(line->point2.y - line->point1.y, 2));
    line->differentials.x = line->point2.x - line->point1.x;
    line->differentials.y = line->point2.y - line->point1.y;
    line->angle = atan2(line->differentials.y, line->differentials.x);
}
Line line_from_points(Point p1, Point p2) {
    Line line;
    line.point1 = p1;
    line.point2 = p2;
    updateLine(&line);
    return line;
}

Line line_from_polar(float distance, float angle) {
    Point p1 = {0, 0};
    Point p2 = {distance * cos(angle), distance * sin(angle)};
    return line_from_points(p1, p2);
}

Point middle_point(Line* line) {
    return (Point){(line->point1.x + line->point2.x) / 2.0, (line->point1.y + line->point2.y) / 2.0};
}

Line perpendicular_bisector(Line* line, float length) {
    Point mid = middle_point(line);
    float dx = line->differentials.x;
    float dy = line->differentials.y;

    // slope of perpendicular line
    float slope = (dy != 0) ? -dx / dy : 0; // loop to 0 if dy is 0

    // Create a new point on the perpendicular bisector
    float length_x = length / sqrt(1 + slope * slope); // from sqrt(x^2 + (slope*x)^2) = length
    float length_y = slope * length_x;
    Point new_point = {mid.x + length_x, mid.y + length_y}; // Move by length units perpendicular

    Line bisector = line_from_points(mid, new_point);
    return bisector;
}

void pos_transform(Point* point, State* state) {
    // matrix rotation + current position translation
    float x_new = (point->x * cos(state->angle) - sin(state->angle) * point->y) + state->pos.x;
    float y_new = (point->x * sin(state->angle) + cos(state->angle) * point->y) + state->pos.y;
    point->x = x_new;
    point->y = y_new;
}
Point point_from_polar(float distance, float angle) {
    // Convert polar coordinates to Cartesian coordinates
    float x = distance * cos(angle);
    float y = distance * sin(angle);
    return (Point){x, y};
}
