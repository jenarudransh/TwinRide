# TwinRide-X -- Intelligent Vehicle Suspension Digital Twin

TwinRide-X is a MATLAB/Simulink-based vehicle suspension modelling and
analysis project developed for the LTTS Techgium challenge. The project
brings together a quarter-car suspension model, road-profile inputs,
simulation comparison, sensor modelling, Kalman-filter-based estimation,
and an AI modelling workflow.

## Project Overview

The project is structured to model and analyze the dynamic response of a
quarter-car suspension system. MATLAB scripts support parameter
configuration, road-profile generation, numerical simulation, Simulink
preparation, result plotting, and model comparison.

The wider implementation also includes sensor and estimation components
and an AI workflow for learning from generated simulation data.

## Main Components

-   **Quarter-car model:** Represents sprung and unsprung vehicle masses
    and suspension/tyre dynamics.
-   **Road profile:** Provides road disturbance input for simulation.
-   **Simulink model:** `Simulink/TwinRideX_QuarterCar.slx` implements
    the quarter-car model in Simulink.
-   **Model comparison:** MATLAB scripts support comparison between
    numerical and Simulink model results.
-   **Sensor model:** Contains the sensor-related modelling workflow.
-   **Kalman filter:** Contains state-estimation implementation.
-   **AI model:** Includes a generated dataset and saved trained
    classification and regression models.

## Nominal Model Parameters

The nominal parameter values used in the project include:

  Parameter   Description                              Value
  ----------- -------------------------------- -------------
  `ms`        Sprung mass                             300 kg
  `mu`        Unsprung mass                            40 kg
  `ks`        Suspension stiffness                18,000 N/m
  `cs`        Suspension damping coefficient     1,500 N·s/m
  `kt`        Tyre stiffness                     200,000 N/m
  `ct`        Tyre damping coefficient               0 N·s/m

These are the nominal values recorded for the project; check the current
parameter script for the values used in a particular simulation run.

## Known Project Files

The project has included the following MATLAB scripts:

-   `main.m`
-   `parameters.m`
-   `quarter_car_ode.m`
-   `road_profile.m`
-   `prepare_simulink.m`
-   `compare_models.m`
-   `plot_simulink_results.m`

The project has also included the following model and AI artifacts:

-   `Simulink/TwinRideX_QuarterCar.slx`
-   `AI_Model/Dataset/TwinRideX_AI_Dataset.mat`
-   `AI_Model/Models/TwinRideX_AI_Models.mat`

The saved AI model workflow has used the MATLAB variables
`classificationModel` and `regressionModel`.

## Repository Layout

The project has been organized around these areas:

``` text
TwinRideX/
├── AI_Model/
│   ├── Dataset/
│   └── Models/
├── Kalman_Filter/
├── Sensor_Model/
├── Simulink/
│   └── TwinRideX_QuarterCar.slx
├── Results/
├── main.m
├── parameters.m
├── quarter_car_ode.m
├── road_profile.m
├── prepare_simulink.m
├── compare_models.m
└── plot_simulink_results.m
```

This is a guide to the known project organization. Preserve any
additional source files and subfolders that are present in the actual
project directory.

## Software Requirements

-   MATLAB (the project was developed using MATLAB R2026a)
-   Simulink
-   Required MATLAB toolboxes for the scripts and models included in the
    repository

The exact toolbox requirements should be confirmed against the functions
and blocks used in the checked-in version.

## Getting Started

1.  Clone or download this repository.
2.  Open MATLAB.
3.  Set the MATLAB current folder to the repository root.
4.  Review `parameters.m` and the road-profile configuration before
    running a simulation.
5.  Run `main.m` for the MATLAB workflow.
6.  Open `Simulink/TwinRideX_QuarterCar.slx` to inspect or run the
    Simulink model.
7.  Use the comparison and plotting scripts after the required
    simulation outputs have been generated.
8.  Review the `AI_Model`, `Kalman_Filter`, and `Sensor_Model` folders
    for their respective workflows.

Run scripts from the project root unless their own comments or path
setup specify otherwise.

## Reproducibility and Git Notes

-   Keep MATLAB source files (`.m`), Simulink models (`.slx`), and
    required project data/model files (`.mat`) when they are necessary
    to reproduce the work.
-   Review large `.mat` files before pushing; GitHub blocks ordinary Git
    files larger than 100 MB.
-   Do not commit MATLAB autosave files, cache folders, generated code,
    or temporary simulation artifacts unless they are deliberately part
    of the deliverable.
-   Keep important plots and result files in `Results/` if they are
    useful evidence of the implementation.
-   Record any additional toolbox requirements and exact run sequence as
    the project is finalized.

## Author

**Rudransh Jena**\
GitHub: [@jenarudransh](https://github.com/jenarudransh)
