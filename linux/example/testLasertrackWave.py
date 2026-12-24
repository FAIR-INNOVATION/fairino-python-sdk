from fairino import Robot
import time


def test_laser_track_wave(robot):
    """Laser tracking with weaving test"""
    print("\n========== Laser Tracking with Weave Test ==========")

    # Define motion points
    startjointPos = [-81.758, -109.846, 123.298, -102.831, -85.423, -99.983]
    startdescPose = [-184.906, 314.881, 49.158, 0.081, 5.064, 19.468]

    j1 = [-83.296, -109.024, 128.239, -108.472, -85.441, -101.526]
    j2 = [-66.522, -99.510, 121.805, -112.900, -85.421, -84.698]
    desc_pos1 = [-175.533, 313.407, 12.851, 0.081, 5.064, 19.468]
    desc_pos2 = [-286.763, 314.877, 12.771, 0.080, 5.064, 19.468]

    offset_pos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    epos = [0.0, 0.0, 0.0, 0.0]

    tool = 1
    user = 0
    vel = 2.0
    acc = 100.0
    ovl = 100.0
    oacc = 100.0
    blendR = -1.0
    flag = 0
    search = 0
    blendMode = 0
    velAccMode = 0

    # Set speed to 20%
    robot.SetSpeed(20)

    # MoveJ to start point
    rtn = robot.MoveJ(joint_pos=startjointPos, desc_pos=startdescPose, tool=tool, user=user,
                      vel=vel, acc=acc, ovl=ovl, exaxis_pos=epos,
                      blendT=-1.0, offset_flag=flag, offset_pos=offset_pos)
    print(f"movej start errcode:{rtn}")

    # MoveJ to point 1
    rtn = robot.MoveJ(joint_pos=j1, desc_pos=desc_pos1, tool=tool, user=user,
                      vel=vel, acc=acc, ovl=ovl, exaxis_pos=epos,
                      blendT=-1.0, offset_flag=flag, offset_pos=offset_pos)
    print(f"movej j1 errcode:{rtn}")

    # Start weaving
    rtn = robot.WeaveStart(0)
    print(f"WeaveStart rtn is {rtn}")

    # Turn on laser tracking (sensor type 6)
    robot.LaserTrackingTrackOnOff(1, 6)

    # MoveL with weaving and laser tracking
    rtn = robot.MoveL(desc_pos=desc_pos2, tool=tool, user=user, joint_pos=j2,
                      vel=vel, acc=acc, ovl=ovl, blendR=blendR, blendMode=blendMode,
                      exaxis_pos=epos, search=search, offset_flag=flag, offset_pos=offset_pos,
                      oacc=oacc, config=-1, velAccParamMode=velAccMode, overSpeedStrategy=0, speedPercent=10)
    print(f"movel errcode:{rtn}")

    # Turn off laser tracking
    robot.LaserTrackingTrackOnOff(0, 6)

    # End weaving
    rtn = robot.WeaveEnd(0)
    print(f"WeaveEnd rtn is {rtn}")


def main():
    # Establish connection with the robot controller
    robot = Robot.RPC('192.168.58.2')
    time.sleep(0.5)  # Wait for connection and data reception

    # Run the laser tracking weave test
    test_laser_track_wave(robot)

    # Close connection
    robot.CloseRPC()


if __name__ == "__main__":
    main()