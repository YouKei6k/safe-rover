# One detected object (F-01, F-02, F-03)
string class_name              # person, helmet, no_helmet, vest, no_vest, excavator (12/8 확정)
float32 confidence             # 0.0 ~ 1.0
int32 x_min                    # bounding box in image pixels
int32 y_min
int32 x_max
int32 y_max
bool has_position              # false if depth was invalid (too close, reflection)
geometry_msgs/Point position   # 3D position in camera frame (m)
string ppe_status              # person only: OK, NO_HELMET, NO_VEST, NO_PPE, NEED_CHECK
