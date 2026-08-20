#include "Logger.h"

Logger::Logger(const std::string& filename) {
    file.open(filename);
    // Header row: truth and estimate side by side so a plot of est_roll against
    // roll is one column pair away, not a reconstruction job.
    file << "t,"
         << "px,py,pz,alt_meas,"
         << "vx,vy,vz,"
         << "roll,pitch,yaw,"
         << "est_roll,est_pitch,est_yaw,"
         << "gyro_x,gyro_y,gyro_z,"
         << "accel_x,accel_y,accel_z,"
         << "p,q,r,"
         << "motor,tau_x,tau_y,tau_z,"
         << "demand_roll,demand_pitch,servo_left_us,servo_right_us,status\n";
}

void Logger::log(const SystemState& state, float time) {
    file << time << ","
         << state.position.x << "," << state.position.y << "," << state.position.z << ","
         << state.altitudeMeasured << ","
         << state.velocity.x << "," << state.velocity.y << "," << state.velocity.z << ","
         << state.orientation.roll << "," << state.orientation.pitch << "," << state.orientation.yaw
         << "," << state.attitudeEstimate.roll << "," << state.attitudeEstimate.pitch << ","
         << state.attitudeEstimate.yaw << ","
         << state.imuMeasured.gyro.x << "," << state.imuMeasured.gyro.y << ","
         << state.imuMeasured.gyro.z << ","
         << state.imuMeasured.accel.x << "," << state.imuMeasured.accel.y << ","
         << state.imuMeasured.accel.z << ","
         << state.angularVel.x << "," << state.angularVel.y << "," << state.angularVel.z
         << "," << state.motorOutput << "," << state.commandedTorqueBody.x << ","
         << state.commandedTorqueBody.y << "," << state.commandedTorqueBody.z << ","
         << state.surfaceDemand.roll << "," << state.surfaceDemand.pitch << ","
         << state.servoCommand.leftUs << "," << state.servoCommand.rightUs << ","
         << static_cast<int>(state.flightStatus) << "\n";
}
