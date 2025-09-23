import os

def clear_terminal():
    if os.name == 'nt':
        _ = os.system('cls') #type: ignore
    else:
        _ = os.system('clear') #type: ignore

def calculate_weight_diversity(particles):
    particle_weights = [particle.weight for particle in particles]
    average = sum(particle_weights) / len(particle_weights)
    total_deviation = 0
    for weight in particle_weights:
        total_deviation += abs(weight - average)
    return total_deviation / len(particle_weights)

def log_info(average_pose, true_pose, delta_pose, weight_diversity, time_taken):
    clear_terminal()
    print("True pose: ")
    print("X:       ", true_pose.x)
    print("Y:       ", true_pose.y)
    print("Heading: ", true_pose.heading)
    print("--------------------------------")
    print("Average pose: ")
    print("X:       ", average_pose.x)
    print("Y:       ", average_pose.y)
    print("Heading: ", average_pose.heading)
    print("--------------------------------")
    print("Delta pose: ")
    print("X:       ", delta_pose.x)
    print("Y:       ", delta_pose.y)
    print("Heading: ", delta_pose.heading)
    print("--------------------------------")
    print("Mean avg deviation: ", weight_diversity)
    print("Time taken: ", time_taken)
