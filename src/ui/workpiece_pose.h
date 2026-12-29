#pragma once
class QWidget;
class RobotModel;

// Preview the pose in the scene. Only an accepted preview becomes a workpiece.
bool editWorkpiecePose(QWidget *parent, RobotModel &model);
