% Matrice di trasformazione omogenea 4x4 (convenzione dh).

%   a     - distanza lungo x_{i} tra z_{i-1} e z_{i}
%   alpha - angolo attorno a x_{i} tra z_{i-1} e z_{i}
%   d     - distanza lungo z_{i-1} tra x_{i-1} e x_{i}
%   theta - angolo attorno a z_{i-1} tra x_{i-1} e x_{i}



function T = dhTransform(a, alpha, d, theta)

ct = cos(theta);
st = sin(theta);
ca = cos(alpha);
sa = sin(alpha);

T = [ ct,  -st*ca,   st*sa,   a*ct;
      st,   ct*ca,  -ct*sa,   a*st;
       0,      sa,      ca,      d;
       0,       0,       0,      1];

end
