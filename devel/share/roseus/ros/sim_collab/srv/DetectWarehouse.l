;; Auto-generated. Do not edit!


(when (boundp 'sim_collab::DetectWarehouse)
  (if (not (find-package "SIM_COLLAB"))
    (make-package "SIM_COLLAB"))
  (shadow 'DetectWarehouse (find-package "SIM_COLLAB")))
(unless (find-package "SIM_COLLAB::DETECTWAREHOUSE")
  (make-package "SIM_COLLAB::DETECTWAREHOUSE"))
(unless (find-package "SIM_COLLAB::DETECTWAREHOUSEREQUEST")
  (make-package "SIM_COLLAB::DETECTWAREHOUSEREQUEST"))
(unless (find-package "SIM_COLLAB::DETECTWAREHOUSERESPONSE")
  (make-package "SIM_COLLAB::DETECTWAREHOUSERESPONSE"))

(in-package "ROS")



(if (not (find-package "GEOMETRY_MSGS"))
  (ros::roseus-add-msgs "geometry_msgs"))


(defclass sim_collab::DetectWarehouseRequest
  :super ros::object
  :slots (_category ))

(defmethod sim_collab::DetectWarehouseRequest
  (:init
   (&key
    ((:category __category) "")
    )
   (send-super :init)
   (setq _category (string __category))
   self)
  (:category
   (&optional __category)
   (if __category (setq _category __category)) _category)
  (:serialization-length
   ()
   (+
    ;; string _category
    4 (length _category)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; string _category
       (write-long (length _category) s) (princ _category s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; string _category
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _category (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(defclass sim_collab::DetectWarehouseResponse
  :super ros::object
  :slots (_found _text _confidence _marker _detail ))

(defmethod sim_collab::DetectWarehouseResponse
  (:init
   (&key
    ((:found __found) nil)
    ((:text __text) "")
    ((:confidence __confidence) 0.0)
    ((:marker __marker) (instance geometry_msgs::PoseStamped :init))
    ((:detail __detail) "")
    )
   (send-super :init)
   (setq _found __found)
   (setq _text (string __text))
   (setq _confidence (float __confidence))
   (setq _marker __marker)
   (setq _detail (string __detail))
   self)
  (:found
   (&optional (__found :null))
   (if (not (eq __found :null)) (setq _found __found)) _found)
  (:text
   (&optional __text)
   (if __text (setq _text __text)) _text)
  (:confidence
   (&optional __confidence)
   (if __confidence (setq _confidence __confidence)) _confidence)
  (:marker
   (&rest __marker)
   (if (keywordp (car __marker))
       (send* _marker __marker)
     (progn
       (if __marker (setq _marker (car __marker)))
       _marker)))
  (:detail
   (&optional __detail)
   (if __detail (setq _detail __detail)) _detail)
  (:serialization-length
   ()
   (+
    ;; bool _found
    1
    ;; string _text
    4 (length _text)
    ;; float32 _confidence
    4
    ;; geometry_msgs/PoseStamped _marker
    (send _marker :serialization-length)
    ;; string _detail
    4 (length _detail)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool _found
       (if _found (write-byte -1 s) (write-byte 0 s))
     ;; string _text
       (write-long (length _text) s) (princ _text s)
     ;; float32 _confidence
       (sys::poke _confidence (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; geometry_msgs/PoseStamped _marker
       (send _marker :serialize s)
     ;; string _detail
       (write-long (length _detail) s) (princ _detail s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool _found
     (setq _found (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; string _text
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _text (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;; float32 _confidence
     (setq _confidence (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; geometry_msgs/PoseStamped _marker
     (send _marker :deserialize buf ptr-) (incf ptr- (send _marker :serialization-length))
   ;; string _detail
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _detail (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(defclass sim_collab::DetectWarehouse
  :super ros::object
  :slots ())

(setf (get sim_collab::DetectWarehouse :md5sum-) "660e54711c77393ce7e03d5c8a80592d")
(setf (get sim_collab::DetectWarehouse :datatype-) "sim_collab/DetectWarehouse")
(setf (get sim_collab::DetectWarehouse :request) sim_collab::DetectWarehouseRequest)
(setf (get sim_collab::DetectWarehouse :response) sim_collab::DetectWarehouseResponse)

(defmethod sim_collab::DetectWarehouseRequest
  (:response () (instance sim_collab::DetectWarehouseResponse :init)))

(setf (get sim_collab::DetectWarehouseRequest :md5sum-) "660e54711c77393ce7e03d5c8a80592d")
(setf (get sim_collab::DetectWarehouseRequest :datatype-) "sim_collab/DetectWarehouseRequest")
(setf (get sim_collab::DetectWarehouseRequest :definition-)
      "string category
---
bool found
string text
float32 confidence
geometry_msgs/PoseStamped marker
string detail


================================================================================
MSG: geometry_msgs/PoseStamped
# A Pose with reference coordinate frame and timestamp
Header header
Pose pose

================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

================================================================================
MSG: geometry_msgs/Pose
# A representation of pose in free space, composed of position and orientation. 
Point position
Quaternion orientation

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z

================================================================================
MSG: geometry_msgs/Quaternion
# This represents an orientation in free space in quaternion form.

float64 x
float64 y
float64 z
float64 w
")

(setf (get sim_collab::DetectWarehouseResponse :md5sum-) "660e54711c77393ce7e03d5c8a80592d")
(setf (get sim_collab::DetectWarehouseResponse :datatype-) "sim_collab/DetectWarehouseResponse")
(setf (get sim_collab::DetectWarehouseResponse :definition-)
      "string category
---
bool found
string text
float32 confidence
geometry_msgs/PoseStamped marker
string detail


================================================================================
MSG: geometry_msgs/PoseStamped
# A Pose with reference coordinate frame and timestamp
Header header
Pose pose

================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

================================================================================
MSG: geometry_msgs/Pose
# A representation of pose in free space, composed of position and orientation. 
Point position
Quaternion orientation

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z

================================================================================
MSG: geometry_msgs/Quaternion
# This represents an orientation in free space in quaternion form.

float64 x
float64 y
float64 z
float64 w
")



(provide :sim_collab/DetectWarehouse "660e54711c77393ce7e03d5c8a80592d")


