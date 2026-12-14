%manipulability.m

function mu = manipulability(J, measure)
    % we compute singular values of the Jacobian
    sigma = svd(J);
    
    % we output result depending on requested measure
    if strcmpi(measure, 'sigmamin')
        mu = min(sigma);
    elseif strcmpi(measure, 'detjac')
        mu = abs(det(J));
    elseif strcmpi(measure, 'invcond')
        mu = min(sigma)/max(sigma);
    else
        error('Invalid manipulability measure');
    end

end