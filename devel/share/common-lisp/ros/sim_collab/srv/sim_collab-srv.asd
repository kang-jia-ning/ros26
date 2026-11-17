
(cl:in-package :asdf)

(defsystem "sim_collab-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :geometry_msgs-msg
)
  :components ((:file "_package")
    (:file "DetectWarehouse" :depends-on ("_package_DetectWarehouse"))
    (:file "_package_DetectWarehouse" :depends-on ("_package"))
  ))