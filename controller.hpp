#ifndef CONTROLLER_HPP
#define CONTROLLER_HPP

extern int demand_left;
extern int demand_right;
extern bool autonomous;
void controller_setup();
void controller_feedback();

#endif