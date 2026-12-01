function d = sp_path_distance(P, ref)
% SP_PATH_DISTANCE  Distance [m] from each point (rows of P) to the reference path
% (the contour error) for a waypoint path.
switch ref.type
    case 'path'
        Pt = ref.points;
        d = inf(size(P,1), 1);
        for k = 1:size(Pt,1)-1
            A = Pt(k,:); AB = Pt(k+1,:) - A;
            t = ((P - A)*AB') / (AB*AB');
            t = max(0, min(1, t));
            Q = A + t*AB;
            d = min(d, sqrt(sum((P - Q).^2, 2)));
        end
    otherwise
        error('No path defined for ref.type "%s"', ref.type);
end
end
