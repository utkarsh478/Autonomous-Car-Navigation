#ifndef NAVIGATION_H
#define NAVIGATION_H

class Navigation {

  private:
    float _goal_x;
    float _goal_y;

  public:
    Navigation(float gx, float gy);

    void computeControl(float x, float y, float theta, float &v, float &w);
};

#endif