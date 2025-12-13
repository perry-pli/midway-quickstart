// Code modified from https://github.com/purwar2016/PreciseMovement-library
#include "CatmullRom.h"
#include <cmath>
#include <stdio.h>

CatmullRom::CatmullRom() { }

// Constructor
CatmullRom::CatmullRom(float* pathX, float* pathY, int numPoints)
{
    setPoints(pathX, pathY, numPoints);
    printf("CatmullRom x[0]=%f, y[0]=%f, x[%d]=%f, y[%d]=%f\n", _pathX[0], _pathY[0], numPoints-1, _pathX[numPoints-1], numPoints-1, _pathY[numPoints-1]);
}

// Set the data points.
void CatmullRom::setPoints(float* pathX, float* pathY, int numPoints)
{
    _pathX = pathX;
    _pathY = pathY;
    _numPoints = numPoints;
    printf("CatmullRom x[0]=%f, y[0]=%f, x[%d]=%f, y[%d]=%f\n", _pathX[0], _pathY[0], numPoints-1, _pathX[numPoints-1], numPoints-1, _pathY[numPoints-1]);

}

// Print path to serial monitor neatly.
// void CatmullRom::printPath()
// {
//     Serial.println("-------------------------------------------------------------");
//     Serial.println("PRINTING PATH");
//     Serial.println("x\ty\ti");
//     for (int i = 0; i < _numPoints; i++)
//     {
//         Serial.print(_pathX[i]); Serial.print("\t");
//         Serial.print(_pathY[i]); Serial.print("\t");
//         Serial.println(i);
//     }
//     Serial.println("PRINT PATH COMPLETE");
//     Serial.println("-------------------------------------------------------------");
// }

// Next iteration
bool CatmullRom::next()
{
    if (hasNext())
    {
        // printf("before %f,%f,%f,%d\n", _parameterStepSize, _t, (float)_stepSize, _iterationArrayIndex);
        _t += _parameterStepSize;

        if (_t >= 1)
        {
            // Advance one array index.
            _iterationArrayIndex++;
            int stepSize = _iterationArrayIndex == _numPoints - 3 ? END_STEP_SIZE : _stepSize;
            _parameterStepSize = getParameterStep(_iterationArrayIndex, stepSize);
            _t -= 1; //  _parameterStepSize;
        }
        // printf("after %f,%f,%f,%d\n",  _parameterStepSize, _t, (float)_stepSize, _iterationArrayIndex);
        interpolate(_iterationArrayIndex, _t, &_iterationX, &_iterationY);

        // Serial.print(_iterationX); Serial.print("\t");
        // Serial.print(_iterationY); Serial.print("\t");
        // Serial.print(_parameterStepSize); Serial.print("\t");
        // Serial.print(_t); Serial.print("\t");
        // Serial.println(_iterationArrayIndex);

        return true;
    }
    return false;
}

// Previous iteration
bool CatmullRom::prev()
{
    if (hasPrev())
    {
        _t -= _parameterStepSize;
        if (_t < 0)
        {
            // Back one array index
            _iterationArrayIndex--;
            _parameterStepSize = getParameterStep(_iterationArrayIndex, _stepSize);
            // _t = floor(1.0 / _parameterStepSize) * _parameterStepSize;
            _t = 1 - _parameterStepSize;  // _parameterStepSize must be less than or equal to 1 
        }
        /* else if (_t == 0)
        {
            return prev();
        } */
        interpolate(_iterationArrayIndex, _t, &_iterationX, &_iterationY);

        // Serial.print(_iterationX); Serial.print("\t");
        // Serial.print(_iterationY); Serial.print("\t");
        // Serial.print(_parameterStepSize); Serial.print("\t");
        // Serial.print(_t); Serial.print("\t");
        // Serial.println(_iterationArrayIndex);

        return true;
    }
    return false;
}

// Returns true if next iteration is valid.
bool CatmullRom::hasNext()
{
    if (_iterationArrayIndex >= _numPoints - 1)
    {
        return false;
    }
    else if (_t + _parameterStepSize > 1)
    {
        // return _iterationArrayIndex + 4 < _numPoints;
        return _iterationArrayIndex + 1 < _numPoints - 2;
    }
    else if (_t + _parameterStepSize == 1)
    {
        return _iterationArrayIndex + 1 <= _numPoints - 1;
    }
    else
    {
        return true;
    }    
}

// Returns true if previous iteration is valid.
bool CatmullRom::hasPrev()
{
    if (_t - _parameterStepSize < 0) 
    {
        return _iterationArrayIndex >= 1;  // was > 3
    }
    return true;
}

// Get the interpolated x value at the current interation.
float CatmullRom::getIterationX()
{
    return _iterationX;
}

// Get the interpolated y value at the current interation.
float CatmullRom::getIterationY()
{
    return _iterationY;
}

// Reset the iteration to the beginning with target stepSize.
// The stepSize is the target distance for the iteration. It's not the t parameter which goes from 0 to 1.
void CatmullRom::resetIterator(float stepSize)
{
    _iterationIndex = 0;
    _iterationArrayIndex = 0; // 1; Changed by PL 10/31/2025
    _t = 0;
    _stepSize = stepSize;
    _parameterStepSize = getParameterStep(_iterationArrayIndex, _stepSize);
    interpolate(_iterationArrayIndex, _t, &_iterationX, &_iterationY);
}

// Get the x coordinate in the x path array.
float CatmullRom::getX(int i)
{
    return _pathX[i];
}

// Get the y coordinate in the y path array.
float CatmullRom::getY(int i)
{
    return _pathY[i];
}

float* CatmullRom::getArrayX()
{
    return _pathX;
}

float* CatmullRom::getArrayY()
{
    return _pathY;
}

int CatmullRom::getLength()
{
    return _numPoints;
}

float CatmullRom::getDistance(float x1, float y1, float x2, float y2)
{
    return sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

// Perform catmullRomInterpolation at the ith point on ary using parameter t.
float CatmullRom::catmullRomInterpolation(float* ary, int i, float t)
{
    return 0.5 * (t * t * t * (ary[i + 2] - 3 * ary[i + 1] + 3 * ary[i] - ary[i - 1]) + t * t *
            (-ary[i + 2] + 4 * ary[i + 1] - 5 * ary[i] + 2 * ary[i - 1]) + t * (ary[i + 1] - ary[i - 1]) + 2 * ary[i]);
}

// Perform catmull interolation on the ith point on the x and y array and store the result.
void CatmullRom::interpolate(int i, float t, float* x, float* y)
{
    if (i + 2 < _numPoints && i - 1 >= 0) // changed from <= to <  on 11/16/2025
    {
        *x = catmullRomInterpolation(_pathX, i, t);
        *y = catmullRomInterpolation(_pathY, i, t);
    }
    else if (i == 0 || i + t <= _numPoints-1) // was i+1 < numbPoints - 1
    {
        *x = t*(_pathX[i + 1]-_pathX[i])+_pathX[i];
        *y = t*(_pathY[i + 1]-_pathY[i])+_pathY[i]; 
    }
    else {
        printf("ERROR: interpolate i=%d, t=%f \n", i, t);
    }
}

// Convert the targetStep to the t parameter (0 to 1).
float CatmullRom::getParameterStep(int i, float targetStep)
{
    if (i + 1 <= _numPoints)
    {
        float distance = getDistance(_pathX[i], _pathY[i], _pathX[i + 1], _pathY[i + 1]);
        float step = targetStep / distance;
        // return step < 1 ? step : 1; 
        return 0.2;  // PL fixed it
    }
    else
    {
        // Invalid input
        // Serial.println("ERROR: getParameterStep");
        return -1;
    }
    
}
