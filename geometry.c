#include <math.h>
#include "geometry.h"

#define YAROSLAV_CORRECTOR (M_PI / 2.0) //corrects for diffrences in how angle is measured
//update line values to match what they should be based on two points
void updateLine(Line* line) {
    line->distance = sqrt(pow(line->point2.x - line->point1.x, 2) + pow(line->point2.y - line->point1.y, 2));
    line->differentials.x = line->point2.x - line->point1.x;
    line->differentials.y = line->point2.y - line->point1.y;
    line->angle = atan2(line->differentials.y, line->differentials.x);
}
//create a line from two points
Line line_from_points(Point p1, Point p2) {
    Line line;
    line.point1 = p1;
    line.point2 = p2;
    updateLine(&line);
    return line;
}
//create a line from the (0, 0) to the polar distance and angle
Line line_from_polar(float distance, float angle) {
    Point p1 = {0, 0};
    Point p2 = {distance * cos(angle), distance * sin(angle)};
    return line_from_points(p1, p2);
}
//return middle point of a line
Point middle_point(Line* line) {
    return (Point){(line->point1.x + line->point2.x) / 2.0, (line->point1.y + line->point2.y) / 2.0};
}
//bisector a line with a certain distance from the midpoint
Line perpendicular_bisector(Line* line, float length) {
    Point mid = middle_point(line);
    float dx = line->differentials.x;
    float dy = line->differentials.y;

    Point new_point = {mid.x - dy / line->distance * length, mid.y + dx / line->distance * length}; // Move by length units perpendicular

    Line bisector = line_from_points(mid, new_point);
    return bisector;
}
//transform a local pos to a global one that accounts for robot pos and orientation
void pos_transform(Point* point, State* state) {
    // matrix rotation + current position translation
    float x_new = (point->x * cos(state->heading_rad - YAROSLAV_CORRECTOR) - sin(state->heading_rad - YAROSLAV_CORRECTOR) * point->y) + state->pos.x;
    float y_new = (point->x * sin(state->heading_rad - YAROSLAV_CORRECTOR) + cos(state->heading_rad - YAROSLAV_CORRECTOR) * point->y) + state->pos.y;
    point->x = x_new;
    point->y = y_new;
}
//create a point from polar coords
Point point_from_polar(float distance, float angle) {
    //offsets occur due ir being offset from robot center
    float r = distance + SENSOR_PIVOT_OFFSET;
    float x = r * cos(angle);
    float y = r * sin(angle) + SENSOR_FORWARD_OFFSET;
    return (Point){x, y};
}
