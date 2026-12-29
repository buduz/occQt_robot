#pragma once
class QWidget;
class robot;

// Preview the pose in the scene. Only an accepted preview becomes a workpiece.
bool editWorkpiecePose(QWidget *parent, robot &model);
