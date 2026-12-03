#include "../drawing/graphics.h"
// we convert to void to stop compiler warnings about unused parameters
void drawLine(int x1, int y1, int x2, int y2) {
    (void)x1;
    (void)y1;
    (void)x2;
    (void)y2;
}

void drawRect(int x, int y, int width, int height) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
}

void fillRect(int x, int y, int width, int height) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
}

void drawOval(int x, int y, int width, int height) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
}

void fillOval(int x, int y, int width, int height) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
}

void drawArc(int x, int y, int width, int height, int startAngle, int arcAngle) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
    (void)startAngle;
    (void)arcAngle;
}

void fillArc(int x, int y, int width, int height, int startAngle, int arcAngle) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
    (void)startAngle;
    (void)arcAngle;
}

void drawPolygon(int count, int x[], int y[]) {
    (void)count;
    (void)x;
    (void)y;
}

void fillPolygon(int count, int x[], int y[]) {
    (void)count;
    (void)x;
    (void)y;
}

void drawString(char *text, int x, int y) {
    (void)text;
    (void)x;
    (void)y;
}

void displayImage(char *fileName, int x, int y) {
    (void)fileName;
    (void)x;
    (void)y;
}

void setColour(colour c) {
    (void)c;
}

void setRGBColour(int red, int green, int blue) {
    (void)red;
    (void)green;
    (void)blue;
}

void foreground(void) {
}

void background(void) {
}

void clear(void) {
}

void setWindowSize(int width, int height) {
    (void)width;
    (void)height;
}

void pauseMs(int milliseconds) {
    (void)milliseconds;
}

void waitForClose(void) {
}
