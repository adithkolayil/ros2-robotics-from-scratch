"""Session 4 - 1D Gaussians and the 1D Kalman filter.   >>> YOU WRITE THIS FILE <<<

A belief about the robot's position x is a Gaussian N(mu, var):
    mu  = best guess        var = uncertainty (variance = sigma^2)

The filter repeats two steps:
    PREDICT (robot moves)   -> uncertainty GROWS
    UPDATE  (robot senses)  -> uncertainty SHRINKS

Run the tests:   cd my_robot_localization && python3 -m pytest test -v
"""
import math


def gaussian_pdf(x, mu, var):
    """Probability density of N(mu, var) at x.

        f(x) = 1 / sqrt(2*pi*var) * exp( -(x - mu)^2 / (2*var) )

    var <= 0  -> raise ValueError
    """
    # TODO
    if  var <= 0.0:
        raise ValueError
    else:
        f_x = (1 / ( math.sqrt(2*math.pi*var))) * (math.exp (-((x-mu)**2) /(2 * var)))
        return f_x
    


def predict(mu, var, motion, motion_var):
    """Motion step. The robot moves by `motion` (e.g. from odometry), and that
    motion itself is uncertain with variance `motion_var`.

    Return (new_mu, new_var).
    Lecture section 4: means ADD, variances ADD.
    """
    # TODO
    
    new_mu = mu + motion
    new_var = var + motion_var
    return (new_mu, new_var)


def update(mu, var, z, z_var):
    """Measurement step. Combine the belief N(mu, var) with a measurement
    z that has variance z_var.

    Return (new_mu, new_var).
    Lecture section 5:
        K       = var / (var + z_var)         (Kalman gain, between 0 and 1)
        new_mu  = mu + K * (z - mu)
        new_var = (1 - K) * var
    """
    # TODO
    K = var / (var + z_var)
    new_mu = mu + K * ( z - mu)
    new_var = ( 1-K )*var
    return (new_mu, new_var)
