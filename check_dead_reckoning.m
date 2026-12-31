function check_dead_reckoning()
% Smoke test for the shipped route and default one-second sampling interval.
previousRng = rng;
restoreRng = onCleanup(@() rng(previousRng)); %#ok<NASGU>
deadReckoningHeadless = true;
dead_reckoning;
assert(isequal(flightLog.time(:), (0:245)'), 'Unexpected sample grid.');
assert(all(consistencyReport.curved_waypoint_error_m <= 1e-6));
assert(any(flightLog.lidarMatchedLandmarkCount >= lioParams.minLandmarksForUpdate));
checkErrors(flightLog.deadReckonedENU - flightLog.referenceENU, ...
    comparison.pure_imu_rmse_m, comparison.pure_imu_final_error_m);
checkErrors(flightLog.lioENU - flightLog.referenceENU, ...
    comparison.lio_rmse_m, comparison.lio_final_error_m);
disp('Dead-reckoning smoke test passed.');
end

function checkErrors(residual, rmse, finalError)
assert(isequal(size(residual), [246 3]) && all(isfinite(residual(:))));
expected = norm(residual, 'fro') / sqrt(size(residual, 1));
assert(abs(rmse - expected) <= 1e-10 * max(1, expected));
assert(abs(finalError - norm(residual(end,:))) < 1e-9);
end
