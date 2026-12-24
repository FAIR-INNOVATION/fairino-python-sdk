from fairino import Robot
import time
import threading

# Create a global lock to protect RPC calls
rpc_lock = threading.Lock()

def print_polishing_state_10(robot, prefix=""):
    """Helper function to print polishing state 10 times"""
    pType = 0
    pErr = 0
    pTorque = 0
    pPos = 0.0
    for i in range(10):
        stRtn, pType, pErr, pTorque, pPos = robot.GetPolishingState()
        print(f"[{prefix} state {i+1}/10] rtn={stRtn} type={pType} err={pErr} torque={pTorque} pos={pPos:.3f}")
        time.sleep(0.1)  # Small delay to avoid flooding


def test_swd_polishing(robot):
    """SWD(101) Polishing Test"""
    print("\n========== SWD(101) Polishing Test ==========")
    print(f"SetPolishType(101) rtn={robot.SetPolishType(101)}")
    uploadRtn_SWD = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_SWDPOLISH.lua")
    print(f"OpenLuaUpload(CtrlDev_SWDPOLISH.lua) rtn={uploadRtn_SWD}")
    nameRtn_SWD = robot.SetCtrlOpenLUAName(1, "CtrlDev_SWDPOLISH.lua")
    print(f"SetCtrlOpenLUAName(1,CtrlDev_SWDPOLISH.lua) rtn={nameRtn_SWD}")
    unloadRtn_SWD = robot.UnloadCtrlOpenLUA(1)
    print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_SWD}")
    loadRtn_SWD = robot.LoadCtrlOpenLUA(1)
    print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_SWD}")
    time.sleep(2)
    print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
    print(f"PolishingClearError rtn={robot.PolishingClearError()}")
    print(f"PolishingTorqueSensorReset rtn={robot.PolishingTorqueSensorReset()}")

    for i in range(10):
        vel = 20 + i * 10
        torque = 5 + i * 5
        pos = 1 + i * 1
        mode = i % 3
        touchForce = 5 + i * 5
        touchTime = 100 + i * 100
        weight = 1000 + i * 1000

        print(f"---- SWD cycle {i + 1}/10 ----")
        print(f"PolishingSetTargetVelocity({vel}) rtn={robot.PolishingSetTargetVelocity(vel)}")
        print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
        print(f"PolishingSetTargetPosition({pos}) rtn={robot.PolishingSetTargetPosition(pos)}")
        print(f"PolishingSetOperationMode({mode}) rtn={robot.PolishingSetOperationMode(mode)}")
        print(f"PolishingSetTargetTouchForce({touchForce}) rtn={robot.PolishingSetTargetTouchForce(touchForce)}")
        print(f"PolishingSetTargetTouchTime({touchTime}) rtn={robot.PolishingSetTargetTouchTime(touchTime)}")
        print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
        time.sleep(1)
        print_polishing_state_10(robot, "SWD")

    print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


def test_suhner_polishing(robot):
    """Suhner(103) Polishing Test"""
    print("\n========== SHUNER(103) Polishing Test ==========")
    print(f"SetPolishType(103) rtn={robot.SetPolishType(103)}")
    uploadRtn_SHUNER = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_SUHNERPOLISH.lua")
    print(f"OpenLuaUpload(CtrlDev_SHUNERPOLISH.lua) rtn={uploadRtn_SHUNER}")
    nameRtn_SHUNER = robot.SetCtrlOpenLUAName(1, "CtrlDev_SUHNERPOLISH.lua")
    print(f"SetCtrlOpenLUAName(1,CtrlDev_SHUNERPOLISH.lua) rtn={nameRtn_SHUNER}")
    unloadRtn_SHUNER = robot.UnloadCtrlOpenLUA(1)
    print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_SHUNER}")
    loadRtn_SHUNER = robot.LoadCtrlOpenLUA(1)
    print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_SHUNER}")
    time.sleep(2)

    for i in range(10):
        minPos = -50 - i * 10
        maxPos = 50 + i * 10
        torque = 5 + i * 5
        weight = 1000 + i * 1000

        print(f"---- SHUNER cycle {i + 1}/10 ----")
        print(f"SetPolishPosLimit({minPos},{maxPos}) rtn={robot.SetPolishPosLimit(minPos, maxPos)}")
        print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
        print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
        time.sleep(1)
        print_polishing_state_10(robot, "SHUNER")


def test_fairino_polishing(robot):
    """Fairino(104) Polishing Test"""
    print("\n========== FAIRINO(104) Polishing Test ==========")
    print(f"SetPolishType(104) rtn={robot.SetPolishType(104)}")
    uploadRtn_FAIRINO = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_FAIRINOPOLISH.lua")
    print(f"OpenLuaUpload(CtrlDev_FAIRINOPOLISH.lua) rtn={uploadRtn_FAIRINO}")
    nameRtn_FAIRINO = robot.SetCtrlOpenLUAName(1, "CtrlDev_FAIRINOPOLISH.lua")
    print(f"SetCtrlOpenLUAName(1,CtrlDev_FAIRINOPOLISH.lua) rtn={nameRtn_FAIRINO}")
    unloadRtn_FAIRINO = robot.UnloadCtrlOpenLUA(1)
    print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_FAIRINO}")
    loadRtn_FAIRINO = robot.LoadCtrlOpenLUA(1)
    print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_FAIRINO}")
    time.sleep(2)
    print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
    print(f"PolishingClearError rtn={robot.PolishingClearError()}")

    for i in range(5):
        mode = i % 3
        velLmt = 50 + i * 10
        minPos = i * 10
        maxPos = i * 1000
        torque = 5 + i * 5
        weight = 1000 + i * 1000

        print(f"---- FAIRINO cycle {i + 1}/5 ----")
        print(f"PolishingSetOperationMode({mode}) rtn={robot.PolishingSetOperationMode(mode)}")
        print(f"SetPolishVelLimit({velLmt}) rtn={robot.SetPolishVelLimit(velLmt)}")
        print(f"SetPolishPosLimit({minPos},{maxPos}) rtn={robot.SetPolishPosLimit(minPos, maxPos)}")
        print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
        print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
        time.sleep(1)
        print_polishing_state_10(robot, "FAIRINO")

    print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


def fr_polish_test(robot):
    """FR Polishing联动 Test"""
    print("\n========== FR Polish Test (Fairino 104) ==========")
    with rpc_lock:
        print(f"SetPolishType(104) rtn={robot.SetPolishType(104)}")
        uploadRtn_FR = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_FAIRINOPOLISH.lua")
        print(f"OpenLuaUpload(CtrlDev_FAIRINOPOLISH.lua) rtn={uploadRtn_FR}")
        nameRtn_FR = robot.SetCtrlOpenLUAName(1, "CtrlDev_FAIRINOPOLISH.lua")
        print(f"SetCtrlOpenLUAName(1,CtrlDev_FAIRINOPOLISH.lua) rtn={nameRtn_FR}")
        unloadRtn_FR = robot.UnloadCtrlOpenLUA(1)
        print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_FR}")
        loadRtn_FR = robot.LoadCtrlOpenLUA(1)
        print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_FR}")

    time.sleep(2)

    with rpc_lock:
        print(f"PolishingSetOperationMode(2) rtn={robot.PolishingSetOperationMode(2)}")
        print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
        print(f"PolishingClearError rtn={robot.PolishingClearError()}")
        print(f"PolishingSetWorkPieceWeight(2000) rtn={robot.PolishingSetWorkPieceWeight(2000)}")
        # Handle potential list parameter issue for SetPolishPosLimit based on previous error
        try:
            print(f"SetPolishPosLimit(0,30000) rtn={robot.SetPolishPosLimit([0, 30000])}")
        except Exception as e:
            print(f"SetPolishPosLimit failed: {e}")
        print(f"SetPolishVelLimit(500) rtn={robot.SetPolishVelLimit(500)}")

    exaxisPos = [0.0, 0.0, 0.0, 0.0]
    offdese = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    startJoint = [-148.746, -86.272, -108.480, -68.658, 89.742, 102.035]
    startDesc = [-467.351, -130.931, 387.750, 178.872, 6.499, 19.140]

    with rpc_lock:
        print(
            f"MoveJ(start) rtn={robot.MoveJ(joint_pos=startJoint, desc_pos=startDesc, tool=0, user=0, vel=100, acc=100, ovl=100, exaxis_pos=exaxisPos, blendT=-1, offset_flag=0, offset_pos=offdese)}")
    time.sleep(1)

    jointA = [-146.636, -97.830, -111.163, -55.043, 89.964, 102.031]
    descA = [-502.134, -174.794, 292.532, 178.788, 5.840, 21.269]
    jointB = [-172.690, -94.246, -114.619, -57.090, 90.254, 75.999]
    descB = [-499.011, 66.706, 292.403, -179.266, 3.986, 21.345]

    cycleCount = 1000
    finishedCycles = [0]  # Use list to modify in thread
    is_running = [True]  # Flag to stop thread gracefully

    def motion_thread():
        for i in range(cycleCount):
            if not is_running[0]:
                break

            print(f"---- FR cycle {i + 1}/{cycleCount} ----")

            try:
                with rpc_lock:
                    rtn_torque = robot.PolishingSetTargetTorque(50)
                    print(f"PolishingSetTargetTorque(50) rtn={rtn_torque}")

                    rtn_moveA = robot.MoveL(desc_pos=descA, tool=0, user=0, joint_pos=jointA,
                                            vel=100, acc=100, ovl=100, blendR=-1, blendMode=-1,
                                            exaxis_pos=exaxisPos, search=0, offset_flag=0, offset_pos=offdese,
                                            oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
                    print(f"MoveL(A) rtn={rtn_moveA}")

                time.sleep(0.1)  # Small gap to let main thread acquire lock

                with rpc_lock:
                    rtn_torque2 = robot.PolishingSetTargetTorque(100)
                    print(f"PolishingSetTargetTorque(100) rtn={rtn_torque2}")

                    rtn_moveB = robot.MoveL(desc_pos=descB, tool=0, user=0, joint_pos=jointB,
                                            vel=100, acc=100, ovl=100, blendR=-1, blendMode=-1,
                                            exaxis_pos=exaxisPos, search=0, offset_flag=0, offset_pos=offdese,
                                            oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
                    print(f"MoveL(B) rtn={rtn_moveB}")

                finishedCycles[0] = i + 1
                time.sleep(0.1)

            except Exception as e:
                print(f"Motion thread error: {e}")
                time.sleep(0.5)  # Wait before retrying

    motion = threading.Thread(target=motion_thread)
    motion.daemon = True
    motion.start()

    # Main thread queries polishing state every 500ms
    while motion.is_alive():
        try:
            with rpc_lock:
                stRtn, pType, pErr, pTorque, pPos = robot.GetPolishingState()
            print(
                f"[state] cycle={finishedCycles[0]}/{cycleCount} rtn={stRtn} type={pType} err={pErr} torque={pTorque} pos={pPos:.3f}")
        except Exception as e:
            print(f"State query error: {e}")

        time.sleep(0.5)

    is_running[0] = False
    motion.join()

    print(f"FRpolishtest finished: cycles={finishedCycles[0]}/{cycleCount}")
    with rpc_lock:
        print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


def main():
    # Establish connection with the robot controller
    robot = Robot.RPC('192.168.58.2')
    time.sleep(0.5)  # Wait for connection and data reception

    # Run the desired test (uncomment one at a time)
    test_swd_polishing(robot)
    # test_suhner_polishing(robot)
    # test_fairino_polishing(robot)
    # fr_polish_test(robot)

    robot.CloseRPC()


if __name__ == "__main__":
    main()