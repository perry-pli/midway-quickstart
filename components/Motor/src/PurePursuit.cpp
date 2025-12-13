// Code modified from https://github.com/purwar2016/PreciseMovement-library

#include "PurePursuit.hpp"
#include "CatmullRom.h"
#include <cmath>
#include <esp_timer.h>
#include <esp_log.h>

#define PI 3.14159265358979

static const char* TAG = "PurePursuit";
// Constructor.
PurePursuit::PurePursuit(double LOOK_AHEAD)
{
    _LOOK_AHEAD = LOOK_AHEAD;
	_interpolationStep = DEFAULT_INTERPOLATION_STEP;
	_stop = false;
}

double PurePursuit::getDistance(float x0, float y0, float x1, float y1)
{
	return sqrt((x1 - x0)*(x1 - x0) + (y1 - y0)*(y1 - y0));
}

// This is called internally from PurePursuit to start the path following.
void PurePursuit::start()
{
	_stop = false;
	printf("Interpolation step: %f\n", _interpolationStep);
	(*_path).resetIterator(_interpolationStep);
}

// Check that the robot should be stopped.
// _stop is set to false after path following is complete.
// _stop is false by default, and set to true when starting path following.
bool PurePursuit::checkStop()
{
	return _stop;
}

// Compute the next goal point. Find the point on the path that is closest to the look ahead distance.
void PurePursuit::computeNextGoalPoint(double xPos, double yPos)
{
	CatmullRom& path = *_path;

	float dist = INFINITY;
	float prevDist = INFINITY; // changed from 0
	float minDist = INFINITY;
	float minIterX = 0;
	float minIterY = 0;
	double iterX = 0;
	double iterY = 0;

	// TODO: No need to use minimum since break condition is prevDist < dist.
	// Simplify code.
	while (true)
	{
		iterX = path.getIterationX();
		iterY = path.getIterationY();

		if (dist > -0.5*_LOOK_AHEAD) prevDist = dist;
		// dist = fab(getDistance(xPos, yPos, iterX, iterY) - _LOOK_AHEAD);
		dist = getDistance(xPos, yPos, iterX, iterY) - _LOOK_AHEAD; // PL - 11/18/23 - eliminate fabs to prefer points beyond lookahead distance
		if (dist > -0.5*_LOOK_AHEAD && dist < minDist)
		{
			minDist = dist;
			minIterX = iterX;
			minIterY = iterY;
		}

		// Serial.print(iterX); Serial.print("\t");
		// Serial.print(iterY); Serial.print("\t");
		// Serial.print(prevDist); Serial.print("\t");
		// Serial.println(dist);

		
		if (prevDist < dist || !path.hasNext()) // break when we reach the end of the path or the distance starts increasing
		{
			if (prevDist < dist)
			{
				path.prev();
			}
			break;
		}
		else
		{
			path.next();
		}
	}
	_goalX = minIterX;
	_goalY = minIterY;
	// printf("Last points: %f, %f, dist: %f \n", _goalX, _goalY, minDist);

	// Ensures that the stop condition can be met.
	// Stop condition involves path.hasNext();
	if (!path.hasNext()) { // at the end of the path, use the last point
		_goalX = iterX;
		_goalY = iterY;
		printf("Last points: %f, %f \n", _goalX, _goalY);
	}
}

// Returns the curvature computed by the pure pursuit algorithm. 
double PurePursuit::getCurvature()
{
	return _curvature;
}

// This is called frequently during path following.
// It computes the next goal point and the curvature.
void PurePursuit::compute(double xPos, double yPos, double heading)
{
	
	CatmullRom& path = (*_path);

	double phi = heading + PI / 2.0;
	// 2, 3. Find the goal point.
	computeNextGoalPoint(xPos, yPos);


	// 4. Transform the goal point to vehicle coordinates.
	// First translate it such that the origin is the robot.
	float xGoalTranslated = _goalX - xPos;
	float yGoalTranslated = _goalY - yPos;
	// Second rotate the coordinate system such that the wheel axle points to the x-axis.
	double xGoalRelRobot = xGoalTranslated * cos(phi) + yGoalTranslated * sin(phi);
	_YGoalRelRobot = xGoalTranslated * cos(heading) + yGoalTranslated * sin(heading);

	// 5. Calculate the curvature.
	// _curvature = 2 * xGoalRelRobot / _LOOK_AHEAD / _LOOK_AHEAD;
	// distance may not be LOOK_AHEAD if the path is too far away
	double dist = getDistance(xPos, yPos, _goalX, _goalY);
	_curvature = 2 * xGoalRelRobot / dist / dist;


	// 6. Update the vehicle's position.
	// Vehicle's position is updated using dead reckoning at set interval.

	// printf("%f,%f,%f,%f,%f,%f\n", xPos, yPos, heading, _goalX, _goalY, (float) _curvature);
	// Print debug info
	// Serial.print("c: "); Serial.print(_curvature);
	// Serial.print(", xPos: "); Serial.print(xPos);
	// Serial.print(", yPos: "); Serial.print(yPos);
	// Serial.print(", xGoal: "); Serial.print(_goalX);
	// Serial.print(", yGoal: "); Serial.println(_goalY);

	// Serial.print(_goalX); Serial.print("\t");
	// Serial.println(_goalY);

	// 7. Check for stop condition
	if (!path.hasNext())
	{
		// Check for stoping condition
		// int length = path.getLength();
		// float p0x = path.getX(length - 2);
		// float p0y = path.getY(length - 2);
		// float p1x = path.getX(length - 1);
		// float p1y = path.getY(length - 1);
		// float p2x = xPos;
		// float p2y = yPos;
		// float phi1 = atan2(p1y - p0y, p1x - p0x);
		// float phi2 = atan2(p2y - p1y, p2x - p1x);
		// float theta = fabs(phi2 - phi1);
		// if (theta < PI/2 || theta > 3*PI/2)
		// {
		// 	// Serial.println("STOP TRUE");
		// 	// Serial.print(p0x); Serial.print("\t");
		// 	// Serial.print(p0y); Serial.print("\t");
		// 	// Serial.print(p1x); Serial.print("\t");
		// 	// Serial.print(p1y); Serial.print("\t");
		// 	// Serial.print(p2x); Serial.print("\t");
		// 	// Serial.print(p2y); Serial.print("\t");
		// 	// Serial.print(phi1); Serial.print("\t");
		// 	// Serial.print(phi2); Serial.print("\t");
		// 	// Serial.println(theta);
		// 	_stop = true;
		// }
		if (dist <= 0.01) _stop = true;
	}

}

// Set the path for the path follower to follow. 
void PurePursuit::setPath(float* pathX, float* pathY, int pathLength)
{
	if (pathLength < MIN_PATH_LENGTH)
	{
		ESP_LOGI(TAG, "ERROR: Path length must be minimum of %d", MIN_PATH_LENGTH);
		return;
	}
	if (_path == nullptr)
	{
		_path = new CatmullRom();
	}
	(*_path).setPoints(pathX, pathY, pathLength);
}

// Set the path for the path follower to follow.
// The path is encapsulated within the CatmullRom class.
// See setPath(float* pathX, float* pathY, int pathLength) as well
void PurePursuit::setPath(CatmullRom* path)
{
	delete _path;
	_path = path;
}

// Return the path. The path is encapsulated within the CatmullRom class.
CatmullRom* PurePursuit::getPath()
{
	return _path;
}

// Return the pointer to the x path array.
float* PurePursuit::getArrayX()
{
	return (*_path).getArrayX();
}

// Return the pointer to the y path array.
float* PurePursuit::getArrayY()
{
	return (*_path).getArrayY();
}

// Return the current goal point x value.
float PurePursuit::getGoalX()
{
	return (float)_goalX;
}

// Return the current goal point y value.
float PurePursuit::getGoalY()
{
	return (float)_goalY;
}

// Set the target interpolation step used. 
// Note that CatmullRom class ecapsulates the path. 
// The camullrom interpolation is done on the path to make path following smoother with less data points.
void PurePursuit::setInterpolationStep(float interpolationStep)
{
	_interpolationStep = interpolationStep;
}