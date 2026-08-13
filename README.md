# Influence of Flange Contact on the Curving Behaviour of Rail Vehicles

This repository contains the MATLAB and Simulink files developed for the MSc dissertation:

**Influence of Flange Contact on the Curving Behaviour of Rail Vehicles**

The project extends an existing G-scale longitudinal train model with a reduced-order equivalent-wheelset model. It is used to investigate lateral track deviation, the onset of modelled flange contact and the effect of curve radius on the calculated flange-contact force.

## Software requirement

The model was developed and tested using MATLAB R2025b with Simulink.

## Repository contents

- `GScaleModelMatlab.m` - initialises the parameters of the existing G-scale train model.
- `GScaleModelSimulink.slx` - implements the existing longitudinal train model.
- `DavisResistance.m` - calculates the Davis resistance and train mass.
- `Track.m` - defines the original track curvature and gradient.
- `Prepare_Study_Input.m` - runs the longitudinal model and prepares the motor-force input.
- `Wheelset_6DOF_Coupled.slx` - implements the coupled equivalent-wheelset simulation.
- `Wheelsets_6DOF_Final.m` - calculates the track-relative wheelset forces, moments, curvature and lateral deviation.
- `Flange_Contact.m` - runs the controlled flange-contact cases.
- `Radius_Study.m` - compares the responses for curve radii of 0.4, 0.6, 0.8 and 1.0 m.

## Running the model

Place all MATLAB and Simulink files in the same folder.

Run the files in the following order:

1. Run `Prepare_Study_Input.m`.
2. Run `Flange_Contact.m` for the controlled flange-contact cases.
3. Run `Radius_Study.m` for the curve-radius comparison.

`Prepare_Study_Input.m` must be run before either study script because it creates the motor-force input required by the equivalent-wheelset model.

## Main model assumptions

- One equivalent wheelset represents one quarter of the total train mass.
- One quarter of the total train motor force is applied to the equivalent wheelset.
- The route consists of a straight, a quarter-circle curve and a second straight.
- Tread guidance is limited to a prescribed value of 6 N.
- Modelled flange contact is activated at an effective numerical threshold of 1.75 mm.
- The 2.0 mm value is used only as a separate lateral-deviation assessment limit.
- The flange-contact stiffness and damping coefficients are prescribed model parameters and have not been experimentally calibrated.
- The reported flange-contact forces are reconstructed model estimates rather than experimentally validated wheel-rail contact forces.

## Outputs

`Flange_Contact.m` produces:

- a comparison of the four controlled initial-condition cases;
- the corresponding reconstructed flange-contact forces;
- the baseline trajectory, curvature, deviation and yaw response.

`Radius_Study.m` produces:

- lateral-deviation and contact-force histories for each curve radius;
- peak and sustained-force comparisons;
- a CSV summary table;
- a MAT-file containing the stored study results.

The radius-study output files are saved in a locally generated `radius_study_results` folder.

## Reproducibility

The repository was downloaded into a clean folder and tested using MATLAB R2025b. The executable calculations and simulation parameters are the same as those used to generate the dissertation results. Detailed comments are included to explain the sequence and purpose of the calculations.

## Author

Shilong Liu  
Student number: 3075069  
University of Glasgow