#!/usr/bin/env python3
"""Fly with the keyboard, e.g. to collect images. Do not run together with the landing controller.

t: OFFBOARD and arm, l: AUTO.LAND, w/s: forward/back, a/d: left/right, q/e: up/down, z/x: yaw left/right
"""
import pygame
import rospy
from mavros_msgs.msg import PositionTarget
from mavros_msgs.srv import CommandBool, SetMode

SPEED = 0.8     # m/s
YAW_RATE = 0.5  # rad/s


def main():
    rospy.init_node("keyboard_teleop")
    setpoint_pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=1)
    arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    pygame.init()
    pygame.display.set_mode((200, 200))
    print(__doc__)

    target = PositionTarget()
    target.coordinate_frame = PositionTarget.FRAME_BODY_NED
    target.type_mask = (
        PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
        | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
        | PositionTarget.IGNORE_YAW)

    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return
            if event.type == pygame.KEYDOWN and event.key in (pygame.K_t, pygame.K_l):
                try:
                    if event.key == pygame.K_t:
                        set_mode(custom_mode="OFFBOARD")
                        arm(True)
                    else:
                        set_mode(custom_mode="AUTO.LAND")
                except rospy.ServiceException as error:
                    rospy.logerr(error)

        keys = pygame.key.get_pressed()
        target.header.stamp = rospy.Time.now()
        target.velocity.x = SPEED * (keys[pygame.K_w] - keys[pygame.K_s])
        target.velocity.y = SPEED * (keys[pygame.K_a] - keys[pygame.K_d])
        target.velocity.z = SPEED * (keys[pygame.K_q] - keys[pygame.K_e])
        target.yaw_rate = YAW_RATE * (keys[pygame.K_z] - keys[pygame.K_x])
        setpoint_pub.publish(target)
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
