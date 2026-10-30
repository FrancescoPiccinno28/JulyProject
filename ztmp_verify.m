run('startup_project.m'); clear functions; rehash;
set(0,'DefaultFigureVisible','off');
for tk={'task1_pickPlace','task4_catchBall','task6_throwBall'}
  try, evalc('feval(tk{1});'); fprintf('OK  %s\n',tk{1});
  catch ME, fprintf(2,'ERR %s : %s\n',tk{1},ME.message); end
  close all;
end
set(0,'DefaultFigureVisible','on');
