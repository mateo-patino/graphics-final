#include <iostream>

int main(int argc, char** argv)
{
    /*
    
    For every (t, frame) requested:
        
        compute the Gollum mesh at time t

        put it into a BVH

        feed mesh and scene info into ray tracer

        render and save a single frame

    */

    const int total_duration = 30; // seconds 
    const int fps = 60;
    const int num_frames = total_duration * fps; 

    return 0;
}
