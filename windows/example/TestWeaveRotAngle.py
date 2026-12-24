from fairino import Robot
import time


def main():
    # Establish connection with the robot controller
    robot = Robot.RPC('192.168.58.2')
    time.sleep(0.5)  # Wait for connection and data reception

    print("========== Weave with MoveC Test ==========")

    # Set weave parameters for weave 0
    robot.WeaveSetPara(0, 0, 1.000000, 0, 5.000000, 0.000000, 0.000000, 0, 0, 0, 0, 0, 0.000000, 0.000000, 0.000000,
                       0.000000)

    # Set weave parameters for weave 1
    robot.WeaveSetPara(1, 0, 1.000000, 0, 5.000000, 0.000000, 0.000000, 0, 0, 0, 0, 0, 30.000000, 30.000000, 0.000000,
                       0.000000)

    # Define motion points
    j1 = [-90.290, -102.484, 112.203, -99.719, -90.000, -0.290]
    j2 = [-79.122, -84.761, 95.701, -100.939, -90.000, 10.878]
    j3 = [-101.771, -90.013, 101.215, -101.202, -90.000, -11.771]

    desc_pos1 = [-100.002, 400.001, 300.004, -180.000, 0.000, 0.000]
    desc_pos2 = [-199.977, 499.972, 299.998, 179.999, 0.000, 0.000]
    desc_pos3 = [-0.026, 499.977, 300.000, -180.000, 0.000, -0.000]

    offset_pos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    epos = [0.0, 0.0, 0.0, 0.0]

    tool = 1
    user = 0
    vel = 100.0
    acc = 100.0
    ovl = 20.0
    oacc = 100.0
    blendR = -1.0
    flag = 0
    search = 0
    velAccMode = 0

    # Set speed to 10%
    robot.SetSpeed(10)

    # ========== Weave 0 Test ==========
    print("\n--- Weave 0 Test ---")
    rtn = robot.MoveJ(joint_pos=j1, desc_pos=desc_pos1, tool=tool, user=user,
                      vel=vel, acc=acc, ovl=ovl, exaxis_pos=epos,
                      blendT=-1.0, offset_flag=flag, offset_pos=offset_pos)
    print(f"MoveJ j1 errcode:{rtn}")

    robot.WeaveStart(0)

    rtn = robot.MoveC(desc_pos_p=desc_pos2, tool_p=tool, user_p=user,
                      desc_pos_t=desc_pos3, tool_t=tool, user_t=user,
                      joint_pos_p=j2, joint_pos_t=j3,
                      vel_p=vel, acc_p=acc, exaxis_pos_p=epos, offset_flag_p=flag, offset_pos_p=offset_pos,
                      vel_t=vel, acc_t=acc, exaxis_pos_t=epos, offset_flag_t=flag, offset_pos_t=offset_pos,
                      ovl=ovl, blendR=blendR, oacc=oacc, velAccParamMode=velAccMode)
    print(f"MoveC (weave 0) errcode:{rtn}")

    robot.WeaveEnd(0)

    # ========== Weave 1 Test ==========
    print("\n--- Weave 1 Test ---")
    rtn = robot.MoveJ(joint_pos=j1, desc_pos=desc_pos1, tool=tool, user=user,
                      vel=vel, acc=acc, ovl=ovl, exaxis_pos=epos,
                      blendT=-1.0, offset_flag=flag, offset_pos=offset_pos)
    print(f"MoveJ j1 errcode:{rtn}")

    robot.WeaveStart(1)

    rtn = robot.MoveC(desc_pos_p=desc_pos2, tool_p=tool, user_p=user,
                      desc_pos_t=desc_pos3, tool_t=tool, user_t=user,
                      joint_pos_p=j2, joint_pos_t=j3,
                      vel_p=vel, acc_p=acc, exaxis_pos_p=epos, offset_flag_p=flag, offset_pos_p=offset_pos,
                      vel_t=vel, acc_t=acc, exaxis_pos_t=epos, offset_flag_t=flag, offset_pos_t=offset_pos,
                      ovl=ovl, blendR=blendR, oacc=oacc, velAccParamMode=velAccMode)
    print(f"MoveC (weave 1) errcode:{rtn}")

    robot.WeaveEnd(1)

    # Close connection
    robot.CloseRPC()
    time.sleep(0.1)


if __name__ == "__main__":
    main()