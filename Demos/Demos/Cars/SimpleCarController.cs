using System;
using BepuPhysics;

namespace Demos.Demos.Cars;

struct SimpleCarController
{
    public SimpleCar Car;

    private float steeringAngle;

    public readonly float SteeringAngle { get { return steeringAngle; } }

    public float SteeringSpeed;
    public float MaximumSteeringAngle;

    public float ForwardSpeed;
    public float ForwardForce;
    public float ZoomMultiplier;
    public float BackwardSpeed;
    public float BackwardForce;
    public float IdleForce;
    public float BrakeForce;
    public float WheelBaseLength;
    public float WheelBaseWidth;
    /// <summary>
    /// Fraction of Ackerman steering angle to apply to wheels. Using 0 does not modify the the steering angle at all, leaving the wheels pointed exactly along the steering angle, while 1 uses the full Ackerman angle.
    /// </summary>
    public float AckermanSteering;

    //Track the previous state to force wakeups if the constraint targets have changed.
    private float previousTargetSpeedFWD;
    private float previousTargetForceFWD;
    private float previousTargetSpeedBWD;
    private float previousTargetForceBWD;

    public SimpleCarController(SimpleCar car,
        float forwardSpeed, float forwardForce, float zoomMultiplier, float backwardSpeed, float backwardForce, float idleForce, float brakeForce,
        float steeringSpeed, float maximumSteeringAngle, float wheelBaseLength, float wheelBaseWidth, float ackermanSteering)
    {
        Car = car;
        ForwardSpeed = forwardSpeed;
        ForwardForce = forwardForce;
        ZoomMultiplier = zoomMultiplier;
        BackwardSpeed = backwardSpeed;
        BackwardForce = backwardForce;
        IdleForce = idleForce;
        BrakeForce = brakeForce;
        SteeringSpeed = steeringSpeed;
        MaximumSteeringAngle = maximumSteeringAngle;
        WheelBaseLength = wheelBaseLength;
        WheelBaseWidth = wheelBaseWidth;
        AckermanSteering = ackermanSteering;

        steeringAngle = 0;
        previousTargetForceFWD = 0;
        previousTargetSpeedFWD = 0;
        previousTargetForceBWD = 0;
        previousTargetSpeedBWD = 0;
    }

    [Flags]
    enum WheelDriveType
    {
        FWD = 1 << 0,
        BWD = 1 << 1,
        AWD = FWD | BWD,
    }

    public void Update(Simulation simulation, float dt, float targetSteeringAngle, float targetSpeedFraction, bool zoom, bool brake)
    {
        var steeringAngleDifference = targetSteeringAngle - steeringAngle;
        var maximumChange = SteeringSpeed * dt;
        var steeringAngleChange = MathF.Min(maximumChange, MathF.Max(-maximumChange, steeringAngleDifference));
        var previousSteeringAngle = steeringAngle;

        steeringAngle = MathF.Min(MaximumSteeringAngle, MathF.Max(-MaximumSteeringAngle, steeringAngle + steeringAngleChange));
        if (steeringAngle != previousSteeringAngle)
        {
            float leftSteeringAngle;
            float rightSteeringAngle;

            float steeringAngleAbs = MathF.Abs(steeringAngle);

            if (AckermanSteering > 0 && steeringAngleAbs > 1e-6)
            {
                float turnRadius = MathF.Abs(WheelBaseLength * MathF.Tan(MathF.PI * 0.5f - steeringAngleAbs));
                var wheelBaseHalfWidth = WheelBaseWidth * 0.5f;
                if (steeringAngle > 0)
                {
                    rightSteeringAngle = MathF.Atan(WheelBaseLength / (turnRadius - wheelBaseHalfWidth));
                    rightSteeringAngle = steeringAngle + (rightSteeringAngle - steeringAngleAbs) * AckermanSteering;

                    leftSteeringAngle = MathF.Atan(WheelBaseLength / (turnRadius + wheelBaseHalfWidth));
                    leftSteeringAngle = steeringAngle + (leftSteeringAngle - steeringAngleAbs) * AckermanSteering;
                }
                else
                {
                    rightSteeringAngle = MathF.Atan(WheelBaseLength / (turnRadius + wheelBaseHalfWidth));
                    rightSteeringAngle = steeringAngle - (rightSteeringAngle - steeringAngleAbs) * AckermanSteering;

                    leftSteeringAngle = MathF.Atan(WheelBaseLength / (turnRadius - wheelBaseHalfWidth));
                    leftSteeringAngle = steeringAngle - (leftSteeringAngle - steeringAngleAbs) * AckermanSteering;
                }
            }
            else
            {
                leftSteeringAngle = steeringAngle;
                rightSteeringAngle = steeringAngle;
            }

            //By guarding the constraint modifications behind a state test, we avoid waking up the car every single frame.
            //(We could have also used the ApplyDescriptionWithoutWaking function and then explicitly woke the car up when changes occur.)
            Car.Steer(simulation, Car.FrontLeftWheel, leftSteeringAngle);
            Car.Steer(simulation, Car.FrontRightWheel, rightSteeringAngle);
        }

        float newTargetSpeedFWD = 0, newTargetForceFWD = 0;
        float newTargetSpeedBWD = 0, newTargetForceBWD = 0;

        WheelDriveType driveWheels = WheelDriveType.FWD;
        WheelDriveType brakeWheels = WheelDriveType.BWD;

        if(driveWheels.HasFlag(WheelDriveType.FWD))
        {
            if (targetSpeedFraction > 0)
            {
                newTargetForceFWD = zoom ? ForwardForce * ZoomMultiplier : ForwardForce;
                newTargetSpeedFWD = targetSpeedFraction * (zoom ? ForwardSpeed * ZoomMultiplier : ForwardSpeed);
            }
            else if (targetSpeedFraction < 0)
            {
                newTargetForceFWD = zoom ? BackwardForce * ZoomMultiplier : BackwardForce;
                newTargetSpeedFWD = targetSpeedFraction * (zoom ? BackwardSpeed * ZoomMultiplier : BackwardSpeed);
            }
            else
            {
                newTargetForceFWD = IdleForce;
                newTargetSpeedFWD = 0;
            }
        }

        if(driveWheels.HasFlag(WheelDriveType.BWD))
        {
             if (targetSpeedFraction > 0)
            {
                newTargetForceBWD = zoom ? ForwardForce * ZoomMultiplier : ForwardForce;
                newTargetSpeedBWD = targetSpeedFraction * (zoom ? ForwardSpeed * ZoomMultiplier : ForwardSpeed);
            }
            else if (targetSpeedFraction < 0)
            {
                newTargetForceBWD = zoom ? BackwardForce * ZoomMultiplier : BackwardForce;
                newTargetSpeedBWD = targetSpeedFraction * (zoom ? BackwardSpeed * ZoomMultiplier : BackwardSpeed);
            }
            else
            {
                newTargetForceBWD = IdleForce;
                newTargetSpeedBWD = 0;
            }
        }

        if (brake)
        {
            if(brakeWheels.HasFlag(WheelDriveType.FWD))
            {
                newTargetSpeedFWD = 0;
                newTargetForceFWD = BrakeForce;
            }
            if(brakeWheels.HasFlag(WheelDriveType.BWD))
            {
                newTargetSpeedBWD = 0;
                newTargetForceBWD = BrakeForce;
            }
        }

        if (previousTargetSpeedFWD != newTargetSpeedFWD || previousTargetForceFWD != newTargetForceFWD)
        {
            previousTargetSpeedFWD = newTargetSpeedFWD;
            previousTargetForceFWD = newTargetForceFWD;

            Car.SetSpeed(simulation, Car.FrontLeftWheel, newTargetSpeedFWD, newTargetForceFWD);
            Car.SetSpeed(simulation, Car.FrontRightWheel, newTargetSpeedFWD, newTargetForceFWD);
        }

        if (previousTargetSpeedBWD != newTargetSpeedBWD || previousTargetForceBWD != newTargetForceBWD)
        {
            previousTargetSpeedBWD = newTargetSpeedBWD;
            previousTargetForceBWD = newTargetForceBWD;

            Car.SetSpeed(simulation, Car.BackLeftWheel, newTargetSpeedBWD, newTargetForceBWD);
            Car.SetSpeed(simulation, Car.BackRightWheel, newTargetSpeedBWD, newTargetForceBWD);
        }
    }
}