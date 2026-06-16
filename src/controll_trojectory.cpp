ControllTrajectory::ControllTrajectory() {
    std::cout << "控制轨迹生成" << std::endl;
}


smooth_trajectory ControllTrajectory::smooth_by_qp_trajectory(const cartesian_trajectory& cart_traj){
    smooth_trajectory smooth_traj;
  
    const int N = cart_traj.size();
    if(N < 3){
        std::cout << "轨迹点数过少，无法进行平滑" << std::endl;
        smooth_traj = cart_traj; // 直接返回原始轨迹
        return smooth_traj;
    }
    //横向
    //定义q
    Eigen::VectorXd Q(2 * N); // 包含x和y的变量
    Eigen::VectorXd X_ref(2 * N); // 包含x和y的变量
    Q.setZero();
    for(int i = 0; i < N; ++i){
        X_ref(i * 2) = cart_traj[i].x;
        X_ref(i * 2 + 1) = cart_traj[i].y;
    }
    Q = -2 * X_ref; // 目标函数为最小化与原始轨迹的距离

    //定义p
    Eigen::MatrixXd P_tmp = Eigen::MatrixXd::Zero(2 * N, 2 * N);
    Eigen::Matrix2d I2 = Eigen::Matrix2d::Identity();

    Eigen::Matrix2d W1 = 2.0 * weight_reference_ * I2;
    Eigen::Matrix2d W2 = 2.0 * weight_jerk_ * I2;
    Eigen::Matrix2d W3 = 2.0 * weight_smoothness_ * I2;

    Eigen::Matrix2d block1 = W1 + W2 + W3;
    Eigen::Matrix2d block2 = -2.0 * W1 - W2;
    Eigen::Matrix2d block3 = -4.0 * W1 - W2;
    Eigen::Matrix2d block4 = 5.0 * W1 + 2.0 * W2 + W3;
    Eigen::Matrix2d block5 = 6.0 * W1 + 2.0 * W2 + W3;

    if (N == 3){
        P_tmp.block<2, 2>(0, 0) = block1;
        P_tmp.block<2, 2>(0, 2) = block2;
        P_tmp.block<2, 2>(0, 4) = W1;
        P_tmp.block<2, 2>(2, 2) = 4.0 * W1 + 2.0 * W2 + W3;
        P_tmp.block<2, 2>(2, 4) = block2;
        P_tmp.block<2, 2>(4, 4) = block1;
    }
    else{
        for (int i = 0; i < N; i++)
        {
            if (i == 0) // 第0行
            {
                P_tmp.block<2, 2>(i * 2, i * 2) = block1;
                P_tmp.block<2, 2>(i * 2, (i + 1) * 2) = block2;
                P_tmp.block<2, 2>(i * 2, (i + 2) * 2) = W1;
            }
            else if (i == 1) // 第1行(分块矩阵角度考虑，实际第2行)
            {
                P_tmp.block<2, 2>(i * 2, i * 2) = block4;
                P_tmp.block<2, 2>(i * 2, (i + 1) * 2) = block3;
                P_tmp.block<2, 2>(i * 2, (i + 2) * 2) = W1;
            }
            else if (i == N - 2) // 倒数第2行(分块矩阵角度考虑，实际倒数第4行)
            {
                P_tmp.block<2, 2>(i * 2, i * 2) = block4;
                P_tmp.block<2, 2>(i * 2, (i + 1) * 2) = block2;
            }
            else if (i == N - 1) // 倒数第1行(分块矩阵角度考虑，实际倒数第2行)
            {
                P_tmp.block<2, 2>(i * 2, i * 2) = block1;
            }
            else // 中间其他行
            {
                P_tmp.block<2, 2>(i * 2, i * 2) = block5;
                P_tmp.block<2, 2>(i * 2, (i + 1) * 2) = block3;
                P_tmp.block<2, 2>(i * 2, (i + 2) * 2) = W1;
            }
        }
    }
    P_tmp = P_tmp.selfadjointView<Eigen::Upper>();      // P矩阵 转 上三角矩阵
    Eigen::SparseMatrix<double> P = P_tmp.sparseView(); // 上三角矩阵 转 稀疏矩阵

    // Step 2： 构建边界系数矩阵A
    Eigen::MatrixXd A_tmp = Eigen::MatrixXd::Identity(2 * N, 2 * N); // 创建 2n x 2n 单位矩阵
    Eigen::SparseMatrix<double> A = A_tmp.sparseView();              // 单位矩阵 转 稀疏矩阵

    Eigen::MatrixXd buffer = Eigen::VectorXd::Constant(2 * N, 0.2);      // 构建维度为2*n行 值为0.2的 常数列向量
    buffer(0) = buffer(1) = buffer(2 * N - 2) = buffer(2 * N - 1) = 0.0; // 首、尾点的x、y坐标偏差均为0，即无偏差不做优化
    Eigen::MatrixXd lowerBound = X_ref - buffer;                             // 构建下边界矩阵lowerBound
    Eigen::MatrixXd upperBound = X_ref + buffer;                             // 构建上边界矩阵upperBound

    // Step 5： 坐标点使用osqp进行平滑
    Eigen::VectorXd QPSolution;
    if (!line_solver(P, Q, A, lowerBound, upperBound, QPSolution, N))
    {
        return;
    }






 


    
    Eigen::VectorXd v_ref(N);
    for(int i = 0; i < N; i++){
        v_ref(i) = cart_traj[i].v;
    }
    //纵向
    //step1 定义q
    Eigen::VectorXd Q_l(N);
    for(int i = 0; i < N; i++){
        Q_l(i) = -2 * v_ref(i); // 目标函数为最小化与原始速度的距离
    }

    //step2 定义p
    Eigen::MatrixXd P_l = Eigen::MatrixXd::Zero(N, N);
    for(int i = 0; i < N; i++){
        if(i == 0 || i == N - 1){
            P_l(i, i) = 2.0 * weight_velocity_;
        }
        else if(i == 1 || i == N - 2){
            P_l(i, i) = 4.0 * weight_velocity_ + weight_acceleration_;
            P_l(i, i - 1) = P_l(i, i + 1) = -2.0 * weight_velocity_ - weight_acceleration_;
        }
        else{
            P_l(i, i) = 6.0 * weight_velocity_ + 2.0 * weight_acceleration_ + weight_jerk_;
            P_l(i, i - 1) = P_l(i, i + 1) = -4.0 * weight_velocity_ - weight_acceleration_ - weight_jerk_;
            P_l(i, i - 2) = P_l(i, i + 2) = weight_velocity_ + weight_acceleration_ + weight_jerk_;
        }
    }
    P_l = P_l.selfadjointView<Eigen::Upper>();      // P矩阵 转 上三角矩阵
    Eigen::SparseMatrix<double> P_l_sparse = P_l.sparseView(); // 上三角矩阵 转 稀疏矩阵
    // Step 3： 构建边界系数矩阵A
    Eigen::MatrixXd A_l_tmp = Eigen::MatrixXd::Identity(N, N); // 创建 n x n 单位矩阵
    Eigen::SparseMatrix<double> A_l = A_l_tmp.sparseView();    // 单位矩阵 转 稀疏矩阵

    // Step 4： 构建边界约束
    Eigen::MatrixXd buffer_l = Eigen::VectorXd::Constant(N, 0.2);      // 构建维度为n行 值为0.2的 常数列向量
    buffer_l(0) = buffer_l(N - 1) = 0.0; // 首、尾点的速度偏差均为0，即无偏差不做优化
    Eigen::MatrixXd lowerBound_l = v_ref - buffer_l; // 构建下边界矩阵lowerBound
    Eigen::MatrixXd upperBound_l = v_ref + buffer_l; // 构建上边界矩阵upperBound
    // Step 5： 速度点使用osqp进行平滑
    Eigen::VectorXd QPSolution_l;
    if (!line_solver(P_l_sparse, Q_l, A_l, lowerBound_l, upperBound_l, QPSolution_l, N))
    {
        return;
    }

    




    for(int i = 0; i < N; i++){
        smooth_point point;
        
        point.t = cart_traj[i].t;
        point.x = QPSolution(i * 2);
        point.y = QPSolution(i * 2 + 1);
        point.v = QPSolution_l(i);
        point.a = (i == 0) ? 0.0 : (QPSolution_l(i) - QPSolution_l(i - 1)) / (cart_traj[i].t - cart_traj[i - 1].t);

        if(i == 0){
            point.yaw = cart_traj[i].yaw; // 保持首点的yaw不变
            point.kappa = 0.0; // 首点曲率设为0

        }else if(i == 1){
            point.kappa = 0.0; // 第二点曲率设为0
            point.yaw = atan2(QPSolution(i * 2 + 1) - QPSolution((i - 1) * 2 + 1), QPSolution(i * 2) - QPSolution((i - 1) * 2)); // 第二点yaw根据平滑后的坐标计算
        }else{
            point.yaw = atan2(QPSolution(i * 2 + 1) - QPSolution((i - 1) * 2 + 1), QPSolution(i * 2) - QPSolution((i - 1) * 2)); // 根据平滑后的坐标计算yaw
            point.kappa = atan2(QPSolution(i * 2 + 1) - 2 * QPSolution((i - 1) * 2 + 1) + QPSolution((i - 2) * 2 + 1), QPSolution(i * 2) - 2 * QPSolution((i - 1) * 2) + QPSolution((i - 2) * 2)); // 根据平滑后的坐标计算曲率
        }



        smooth_traj.points.push_back(point);
    }




    return smooth_traj;
}


bool line_solver(const Eigen::SparseMatrix<double> &P, Eigen::MatrixXd &Q, const Eigen::SparseMatrix<double> &A, Eigen::MatrixXd &lowerBound, Eigen::MatrixXd &upperBound, Eigen::VectorXd &QPSolution, const int &n){
    // Step 1： 创建求解器
    OsqpEigen::Solver solver;
    // Step 2： 设置(提升求解速度)
    solver.settings()->setVerbosity(false);
    solver.settings()->setWarmStart(true);
    int num_vars = Q.rows(); // 动态获取：横向是 2N，纵向是 N

    // Step 3： 初始化(7部分)
    solver.data()->setNumberOfVariables(num_vars);   // 变量数
    solver.data()->setNumberOfConstraints(num_vars); // 约束数
    if (!solver.data()->setHessianMatrix(P))  // 海塞矩阵
    {
        return false;
    }
    if (!solver.data()->setGradient(Q)) // Q矩阵
    {
        return false;
    }
    if (!solver.data()->setLinearConstraintsMatrix(A)) // 线性约束矩阵A
    {
        return false;
    }
    if (!solver.data()->setLowerBound(lowerBound)) // 下边界矩阵
    {
        return false;
    }
    if (!solver.data()->setUpperBound(upperBound)) // 上边界矩阵
    {
        return false;
    }

    if (!solver.initSolver())
    {
        return false;
    }

    if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
    {
        return false;
    }
    QPSolution = solver.getSolution();
    return true;
}

Controll_trajectory ControllTrajectory::generate_controll_trajectory(const smooth_trajectory& smooth_traj){
    Controll_trajectory controll_traj;
    for(size_t i = 0; i < smooth_traj.points.size(); ++i){
        Controll_point point;
        point.t = smooth_traj.points[i].t;
        point.a = smooth_traj.points[i].a;
        if(i == 0){
            point.delta = 0.0; // 首点转向角设为0
        }else{
            double delta_yaw = smooth_traj.points[i].yaw - smooth_traj.points[i - 1].yaw;
            while(delta_yaw > M_PI) delta_yaw -= 2 * M_PI; // 归一化到[-pi, pi]
            while(delta_yaw < -M_PI) delta_yaw += 2 * M_PI; // 归一化到[-pi, pi]
            double delta_x = smooth_traj.points[i].x - smooth_traj.points[i - 1].x;
            double delta_y = smooth_traj.points[i].y - smooth_traj.points[i - 1].y;
            double ds = std::sqrt(delta_x * delta_x + delta_y * delta_y);
            double curvature = 0.0;
            if(ds > 1e-6){ // 避免除以零
                curvature = delta_yaw / ds; // 曲率计算
            }
            point.delta = atan(curvature * wheelbase_); // 转向角计算
        }
        controll_traj.points.push_back(point);
    }
    return controll_traj;
}


