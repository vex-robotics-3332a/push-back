import vex #Imports a vex stub
from odom import TrackingWheel, TrackingWheels
import math
'''
Before running tests, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

def create_stub_tracker(movement_amount, wheel_diameter, offset=0) -> TrackingWheel:
    encoder_stub = vex.Rotation(vex.Ports.PORT1, False)
    encoder_stub.set_position(movement_amount * 360/(wheel_diameter * math.pi)) 
    tracker = TrackingWheel(
        encoder=encoder_stub,
        wheel_diameter=wheel_diameter,
        offset=offset
    )
    return tracker

def test_true_distance(): 
    tracker = create_stub_tracker(10, 2)

    print(f"Chord len: {tracker.get_chord_length(30, 31)}")

def test_local_frame_vectors():
    linear_tracker = create_stub_tracker(10, 2)
    horizontal_tracker = create_stub_tracker(5, 2)

    odometry = TrackingWheels(
        linear_tracker,  # Pass as positional argument, not keyword
        horizontal_tracker=horizontal_tracker,
    )

    linear_vector, horizontal_vector = odometry._get_local_frame_vectors(30, 70)
    print("Local frame vecs")
    print(f"Linear vec: {linear_vector.magnitude}")
    print(f"Horizontal vec: {horizontal_vector.magnitude}")

def test_global_frame_vectors():
    linear_tracker = create_stub_tracker(10, 2)
    horizontal_tracker = create_stub_tracker(5, 2)

    odometry = TrackingWheels(
        linear_tracker,  # Pass as positional argument, not keyword
        horizontal_tracker=horizontal_tracker
    )

    vector = odometry.get_global_frame_gain_vector(30, 70)
    print("Global frame vecs")
    print(f"x: {vector.x}")
    print(f"y: {vector.y}")




# test_global_frame_vectors()
# test_local_frame_vectors()
test_true_distance()

