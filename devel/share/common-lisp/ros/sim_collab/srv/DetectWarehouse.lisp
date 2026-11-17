; Auto-generated. Do not edit!


(cl:in-package sim_collab-srv)


;//! \htmlinclude DetectWarehouse-request.msg.html

(cl:defclass <DetectWarehouse-request> (roslisp-msg-protocol:ros-message)
  ((category
    :reader category
    :initarg :category
    :type cl:string
    :initform ""))
)

(cl:defclass DetectWarehouse-request (<DetectWarehouse-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <DetectWarehouse-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'DetectWarehouse-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name sim_collab-srv:<DetectWarehouse-request> is deprecated: use sim_collab-srv:DetectWarehouse-request instead.")))

(cl:ensure-generic-function 'category-val :lambda-list '(m))
(cl:defmethod category-val ((m <DetectWarehouse-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:category-val is deprecated.  Use sim_collab-srv:category instead.")
  (category m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <DetectWarehouse-request>) ostream)
  "Serializes a message object of type '<DetectWarehouse-request>"
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'category))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'category))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <DetectWarehouse-request>) istream)
  "Deserializes a message object of type '<DetectWarehouse-request>"
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'category) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'category) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<DetectWarehouse-request>)))
  "Returns string type for a service object of type '<DetectWarehouse-request>"
  "sim_collab/DetectWarehouseRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'DetectWarehouse-request)))
  "Returns string type for a service object of type 'DetectWarehouse-request"
  "sim_collab/DetectWarehouseRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<DetectWarehouse-request>)))
  "Returns md5sum for a message object of type '<DetectWarehouse-request>"
  "660e54711c77393ce7e03d5c8a80592d")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'DetectWarehouse-request)))
  "Returns md5sum for a message object of type 'DetectWarehouse-request"
  "660e54711c77393ce7e03d5c8a80592d")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<DetectWarehouse-request>)))
  "Returns full string definition for message of type '<DetectWarehouse-request>"
  (cl:format cl:nil "string category~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'DetectWarehouse-request)))
  "Returns full string definition for message of type 'DetectWarehouse-request"
  (cl:format cl:nil "string category~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <DetectWarehouse-request>))
  (cl:+ 0
     4 (cl:length (cl:slot-value msg 'category))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <DetectWarehouse-request>))
  "Converts a ROS message object to a list"
  (cl:list 'DetectWarehouse-request
    (cl:cons ':category (category msg))
))
;//! \htmlinclude DetectWarehouse-response.msg.html

(cl:defclass <DetectWarehouse-response> (roslisp-msg-protocol:ros-message)
  ((found
    :reader found
    :initarg :found
    :type cl:boolean
    :initform cl:nil)
   (text
    :reader text
    :initarg :text
    :type cl:string
    :initform "")
   (confidence
    :reader confidence
    :initarg :confidence
    :type cl:float
    :initform 0.0)
   (marker
    :reader marker
    :initarg :marker
    :type geometry_msgs-msg:PoseStamped
    :initform (cl:make-instance 'geometry_msgs-msg:PoseStamped))
   (detail
    :reader detail
    :initarg :detail
    :type cl:string
    :initform ""))
)

(cl:defclass DetectWarehouse-response (<DetectWarehouse-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <DetectWarehouse-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'DetectWarehouse-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name sim_collab-srv:<DetectWarehouse-response> is deprecated: use sim_collab-srv:DetectWarehouse-response instead.")))

(cl:ensure-generic-function 'found-val :lambda-list '(m))
(cl:defmethod found-val ((m <DetectWarehouse-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:found-val is deprecated.  Use sim_collab-srv:found instead.")
  (found m))

(cl:ensure-generic-function 'text-val :lambda-list '(m))
(cl:defmethod text-val ((m <DetectWarehouse-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:text-val is deprecated.  Use sim_collab-srv:text instead.")
  (text m))

(cl:ensure-generic-function 'confidence-val :lambda-list '(m))
(cl:defmethod confidence-val ((m <DetectWarehouse-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:confidence-val is deprecated.  Use sim_collab-srv:confidence instead.")
  (confidence m))

(cl:ensure-generic-function 'marker-val :lambda-list '(m))
(cl:defmethod marker-val ((m <DetectWarehouse-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:marker-val is deprecated.  Use sim_collab-srv:marker instead.")
  (marker m))

(cl:ensure-generic-function 'detail-val :lambda-list '(m))
(cl:defmethod detail-val ((m <DetectWarehouse-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader sim_collab-srv:detail-val is deprecated.  Use sim_collab-srv:detail instead.")
  (detail m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <DetectWarehouse-response>) ostream)
  "Serializes a message object of type '<DetectWarehouse-response>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'found) 1 0)) ostream)
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'text))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'text))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'confidence))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'marker) ostream)
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'detail))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'detail))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <DetectWarehouse-response>) istream)
  "Deserializes a message object of type '<DetectWarehouse-response>"
    (cl:setf (cl:slot-value msg 'found) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'text) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'text) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'confidence) (roslisp-utils:decode-single-float-bits bits)))
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'marker) istream)
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'detail) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'detail) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<DetectWarehouse-response>)))
  "Returns string type for a service object of type '<DetectWarehouse-response>"
  "sim_collab/DetectWarehouseResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'DetectWarehouse-response)))
  "Returns string type for a service object of type 'DetectWarehouse-response"
  "sim_collab/DetectWarehouseResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<DetectWarehouse-response>)))
  "Returns md5sum for a message object of type '<DetectWarehouse-response>"
  "660e54711c77393ce7e03d5c8a80592d")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'DetectWarehouse-response)))
  "Returns md5sum for a message object of type 'DetectWarehouse-response"
  "660e54711c77393ce7e03d5c8a80592d")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<DetectWarehouse-response>)))
  "Returns full string definition for message of type '<DetectWarehouse-response>"
  (cl:format cl:nil "bool found~%string text~%float32 confidence~%geometry_msgs/PoseStamped marker~%string detail~%~%~%================================================================================~%MSG: geometry_msgs/PoseStamped~%# A Pose with reference coordinate frame and timestamp~%Header header~%Pose pose~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Pose~%# A representation of pose in free space, composed of position and orientation. ~%Point position~%Quaternion orientation~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%================================================================================~%MSG: geometry_msgs/Quaternion~%# This represents an orientation in free space in quaternion form.~%~%float64 x~%float64 y~%float64 z~%float64 w~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'DetectWarehouse-response)))
  "Returns full string definition for message of type 'DetectWarehouse-response"
  (cl:format cl:nil "bool found~%string text~%float32 confidence~%geometry_msgs/PoseStamped marker~%string detail~%~%~%================================================================================~%MSG: geometry_msgs/PoseStamped~%# A Pose with reference coordinate frame and timestamp~%Header header~%Pose pose~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Pose~%# A representation of pose in free space, composed of position and orientation. ~%Point position~%Quaternion orientation~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%================================================================================~%MSG: geometry_msgs/Quaternion~%# This represents an orientation in free space in quaternion form.~%~%float64 x~%float64 y~%float64 z~%float64 w~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <DetectWarehouse-response>))
  (cl:+ 0
     1
     4 (cl:length (cl:slot-value msg 'text))
     4
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'marker))
     4 (cl:length (cl:slot-value msg 'detail))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <DetectWarehouse-response>))
  "Converts a ROS message object to a list"
  (cl:list 'DetectWarehouse-response
    (cl:cons ':found (found msg))
    (cl:cons ':text (text msg))
    (cl:cons ':confidence (confidence msg))
    (cl:cons ':marker (marker msg))
    (cl:cons ':detail (detail msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'DetectWarehouse)))
  'DetectWarehouse-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'DetectWarehouse)))
  'DetectWarehouse-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'DetectWarehouse)))
  "Returns string type for a service object of type '<DetectWarehouse>"
  "sim_collab/DetectWarehouse")