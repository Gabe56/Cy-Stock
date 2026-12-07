#include <math.h>
#include "geometry.h"

#define YAROSLAV_CORRECTOR (M_PI / 2.0)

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

    Point new_point = {mid.x - dy / line->distance * length, mid.y + dx / line->distance * length}; // Move by length units perpendicular

    Line bisector = line_from_points(mid, new_point);
    return bisector;
}

void pos_transform(Point* point, State* state) {
    // matrix rotation + current position translation
    float x_new = (point->x * cos(state->heading_rad - YAROSLAV_CORRECTOR) - sin(state->heading_rad - YAROSLAV_CORRECTOR) * point->y) + state->pos.x;
    float y_new = (point->x * sin(state->heading_rad - YAROSLAV_CORRECTOR) + cos(state->heading_rad - YAROSLAV_CORRECTOR) * point->y) + state->pos.y;
    point->x = x_new;
    point->y = y_new;
}
Point point_from_polar(float distance, float angle) {
    // Convert a sensor reading to robot-center coordinates (x right, y forward).
    // The sensor face is SENSOR_PIVOT_OFFSET in front of the servo pivot and turns with it,
    // so that gap is added to the distance; the pivot itself is fixed at (0, SENSOR_FORWARD_OFFSET).
    float r = distance + SENSOR_PIVOT_OFFSET;
    float x = r * cos(angle);
    float y = r * sin(angle) + SENSOR_FORWARD_OFFSET;
    return (Point){x, y};
}
