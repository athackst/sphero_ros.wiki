# Odometry Fix
At least 2 forks have identified a problem in the odometery coming from the Sphero node.  However, the method for solving this error is different in each fork

[x75/sphero_ros](https://github.com/x75/sphero_ros/commit/778fa126261c819199a09554b1d3fe6ae889c91a)
```
-  odom.twist.twist = Twist(Vector3(data["VELOCITY_X"]/1000.0, 0, 0), Vector3(0, 0, data["GYRO_Z_FILTERED"]*10.0*math.pi/180.0))
+  # odom.twist.twist = Twist(Vector3(data["VELOCITY_X"]/1000.0, 0, 0), Vector3(0, 0, data["GYRO_Z_FILTERED"]*10.0*math.pi/180.0))
+  gyrof = 10.0*math.pi/180.0
+  odom.twist.twist = Twist(Vector3(data["VELOCITY_X"]/1000.0,
+      data["VELOCITY_Y"]/1000.0, 0),
+      Vector3(data["GYRO_H_FILTERED"]*gyrof, data["GYRO_M_FILTERED"]*gyrof,
+      data["GYRO_L_FILTERED"]*gyrof))
```


[eggerdo/sphero_ros](https://github.com/eggerdo/sphero_ros/commit/fba6eba4c4cb58ac2069ce8d59e34ac4641c4119)
```
-            imu = Imu(header=rospy.Header(frame_id="imu_link"))
+            imu = Imu(header=rospy.Header(frame_id="base_link"))
             imu.header.stamp = now
-            imu.orientation.x = data["QUATERNION_Q0"]
-            imu.orientation.y = data["QUATERNION_Q1"]
-            imu.orientation.z = data["QUATERNION_Q2"]
-            imu.orientation.w = data["QUATERNION_Q3"]
-            imu.linear_acceleration.x = data["ACCEL_X_FILTERED"]/4096.0*9.8
-            imu.linear_acceleration.y = data["ACCEL_Y_FILTERED"]/4096.0*9.8
+
+            ### SPHERO: 
+            ###  pitch: -90 when front of sphero is pointing straight down, +90 when straight up
+            ###  roll: -90 when sphero lying on the left, +90 when lying on the right
+            ###  yaw: + when rotating left (ccw), - when turning right (cw) (seen from top)
+            ### ROS: follows the right hand rule, rotating ccw increases the value
+            ###  pitch: +90 when down, +90 when up
+            ###  roll: -90 on the left, +90 on the right
+            ###  yaw: + when rotating left (ccw), - when turning right (cw) (seen from top)
+            ### CONCLUSION: x axis (front/back) is inverted, so we need to invert pitch values
+            roll = data["IMU_ROLL_FILTERED"]*math.pi/180
+            pitch = -data["IMU_PITCH_FILTERED"]*math.pi/180
+            yaw = data["IMU_YAW_FILTERED"]*math.pi/180
+            quat = PyKDL.Rotation.RPY(roll, pitch, yaw).GetQuaternion()
+            imu.orientation = Quaternion(*quat)
+
+            ### SPHERO: X is the pitch axis, Y is roll and Z is yaw
+            ### ROS: X is the roll axis, Y is pitch and Z is yaw
+            ### CONCLUSION: we need to switch x and y values, also because of the
+            ###  conclusion above (inverted x axis) we need to invert the values
+            ###  corresponding to the x axis
+            imu.linear_acceleration.x = -data["ACCEL_Y_FILTERED"]/4096.0*9.8
+            imu.linear_acceleration.y = data["ACCEL_X_FILTERED"]/4096.0*9.8
             imu.linear_acceleration.z = data["ACCEL_Z_FILTERED"]/4096.0*9.8
-            imu.angular_velocity.x = data["GYRO_X_FILTERED"]*10*math.pi/180
-            imu.angular_velocity.y = data["GYRO_Y_FILTERED"]*10*math.pi/180
+            imu.angular_velocity.x = -data["GYRO_Y_FILTERED"]*10*math.pi/180
+            imu.angular_velocity.y = data["GYRO_X_FILTERED"]*10*math.pi/180
             imu.angular_velocity.z = data["GYRO_Z_FILTERED"]*10*math.pi/180
 
             self.imu = imu
             self.imu_pub.publish(self.imu)
-
+            
             odom = Odometry(header=rospy.Header(frame_id="odom"), child_frame_id='base_footprint')
             odom.header.stamp = now
-            odom.pose.pose = Pose(Point(data["ODOM_X"]/100.0,data["ODOM_Y"]/100.0,0.0), Quaternion(0.0,0.0,0.0,1.0))
-            odom.twist.twist = Twist(Vector3(data["VELOCITY_X"]/1000.0, 0, 0), Vector3(0, 0, data["GYRO_Z_FILTERED"]*10.0*math.pi/180.0))
+            # for odometry we are only interested in rotation about the z axis (yaw)
+            odom_quat = PyKDL.Rotation.RotZ(yaw).GetQuaternion();
+            odom.pose.pose = Pose(Point(data["ODOM_X"]/100.0,data["ODOM_Y"]/100.0,0.0), Quaternion(*odom_quat))
+            odom.twist.twist = Twist(Vector3(data["VELOCITY_X"]/1000.0, data["VELOCITY_Y"]/1000.0, 0), Vector3(0, 0, data["GYRO_Z_FILTERED"]*10.0*math.pi/180.0))
             odom.pose.covariance =self.ODOM_POSE_COVARIANCE                
             odom.twist.covariance =self.ODOM_TWIST_COVARIANCE
             self.odom_pub.publish(odom)                      
 
-            #need to publish this trasform to show the roll, pitch, and yaw properly
+            # need to publish this transform to show the roll and pitch properly
+            # we don't use the yaw here, because the base_footprint frame is already 
+            # updated with the yaw value, so we only update the base_link with the 
+            # roll and pitch values and set the yaw value to 0, so the base_link will 
+            # always have the same z orientation as the base_footprint
+            quat_transform = PyKDL.Rotation.RPY(roll, pitch, 0.0).GetQuaternion()
             self.transform_broadcaster.sendTransform((0.0, 0.0, 0.038 ),
-                (data["QUATERNION_Q0"], data["QUATERNION_Q1"], data["QUATERNION_Q2"], data["QUATERNION_Q3"]),
+                (quat_transform[0], quat_transform[1], quat_transform[2], quat_transform[3]),
                 odom.header.stamp, "base_link", "base_footprint")
```

The second is well commented, but the author added a different link to the urdf for some reason.  The former is short, but I wonder if it provides the correct information.  More investigation is needed