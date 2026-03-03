#define _USE_MATH_DEFINES

#include "MultiImages.h"

// 包含必要的 Eigen 头文件
#include <Eigen/Dense>

constexpr int HOMOGRAPHY_MODEL_MIN_POINTS = 4;
// 显式实例化 Matrix<double, 3, 1> 的 cross 函数
template Eigen::Matrix<double, 3, 1> Eigen::MatrixBase<Eigen::Matrix<double, 3, 1>>::cross<Eigen::Matrix<double, 3, 1>>(Eigen::MatrixBase<Eigen::Matrix<double, 3, 1>> const &) const;

MultiImages::MultiImages(const CameraFrame cameraFrame,
						 LINES_FILTER_FUNC *_width_filter,
						 LINES_FILTER_FUNC *_length_filter) : parameter(cameraFrame) //构造函数  parameter是一个对象，后面的parameter就是filename赋值给parameter
{

	for (int i = 0; i < cameraFrame.num; ++i)
	{
#ifndef DP_NO_LOG
		images_data.emplace_back(cameraFrame.img[i],
								 _width_filter,
								 _length_filter,
								 &parameter.debug_dir);
#else
		images_data.emplace_back(cameraFrame.img[i],
								 _width_filter,
								 _length_filter,
								 &parameter.debug_dir);
#endif
	}
}

void MultiImages::updateFrame(const CameraFrame &_cameraFrame) {

	// 更新图像数据
	for (int i = 0; i < _cameraFrame.num; ++i) {
		if (i < images_data.size()) {
			images_data[i].updateImage(_cameraFrame.img[i]);
		} 
	}
}
void MultiImages::doFeatureMatching() const  //images_features[m1]是m1的网格点加上m2的网格点的仿射变换，做了APAP网格局部单应性(apap_homographies)以及特征点变换(apap_matching_points)，设置一些人工的匹配点(pairwise_matches)，更新图像的特征点(images_features)和哪些网格被用到了(apap_overlap_mask)，哪副图的像的哪些网格点被用作了特征点(images_features_mask)
{

	const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();

	images_features.resize(images_data.size());  //都是网格点的

	images_features_mask.resize(images_data.size());

	for (int i = 0; i < images_data.size(); ++i)  //为每张图像的每个网格分配空间以及初始化
	{

		const vector<Point2> &vertices = images_data[i].mesh_2d->getVertices();

		images_features_mask[i].resize(vertices.size(), false);

		for (int j = 0; j < vertices.size(); ++j)
		{
			images_features[i].keypoints.emplace_back(vertices[j], 0);
		}
	}

	pairwise_matches.resize(images_data.size() * images_data.size());
	apap_homographies.resize(images_data.size()); //第一维调整为图像数量
	apap_overlap_mask.resize(images_data.size());
	apap_matching_points.resize(images_data.size());

	for (int i = 0; i < images_data.size(); ++i)
	{
		apap_homographies[i].resize(images_data.size());
		apap_overlap_mask[i].resize(images_data.size());
		apap_matching_points[i].resize(images_data.size());
	}

	const vector<vector<vector<Point2>>> &feature_matches = getFeatureMatches();

	for (int i = 0; i < images_match_graph_pair_list.size(); ++i)  //在遍历每一对匹配图像
	{  
		const pair<int, int> &match_pair = images_match_graph_pair_list[i];

		const int &m1 = match_pair.first, &m2 = match_pair.second;
		if (feature_matches[m1][m2].size() < HOMOGRAPHY_MODEL_MIN_POINTS ||
			feature_matches[m2][m1].size() < HOMOGRAPHY_MODEL_MIN_POINTS)
		{
			cout << "[INFO] Skipping APAP for pair (" << m1 << ", " << m2 << ") due to insufficient matches." << endl
			;
			continue;
		}

		APAP_Stitching::apap_project(feature_matches[m1][m2],   //这里很有意思，是先用匹配点来算出H然后再根据网格点距离这些匹配点的距离算出权重，最后利用权重算出每个网格点的单应性矩阵
									 feature_matches[m2][m1],
									 images_data[m1].mesh_2d->getVertices(), apap_matching_points[m1][m2], apap_homographies[m1][m2]);  //[key] apap_homographies
		APAP_Stitching::apap_project(feature_matches[m2][m1],
									 feature_matches[m1][m2],
									 images_data[m2].mesh_2d->getVertices(), apap_matching_points[m2][m1], apap_homographies[m2][m1]);
		const int PAIR_SIZE = 2; 

		const vector<Point2> *out_dst[PAIR_SIZE] = {&apap_matching_points[m1][m2], &apap_matching_points[m2][m1]};  //存放变换后的网格点

		apap_overlap_mask[m1][m2].resize(apap_homographies[m1][m2].size(), false);
		apap_overlap_mask[m2][m1].resize(apap_homographies[m2][m1].size(), false);

		const int pm_index = m1 * (int)images_data.size() + m2;  //就是图片索引对在pairwise_matches中的位置
		const int m_index[PAIR_SIZE] = {m2, m1};

		vector<DMatch> &D_matches = pairwise_matches[pm_index].matches;   //，里面存的是人工设置的特征匹配点DMatch(int queryIdx, int trainIdx, float distance) 左边算m1 右边算m2的网格点

		for (int j = 0; j < PAIR_SIZE; ++j)  //这里是在遍历每个图像的网格点，人工将网格点和变换后的点对应起来作为新的匹配点
		{
			for (int k = 0; k < out_dst[j]->size(); ++k) //人为匹配关键点
			{

				if ((*out_dst[j])[k].x >= 0 && (*out_dst[j])[k].y >= 0 &&   //* 点在图像内，不能在边界外 */
					(*out_dst[j])[k].x <= images_data[m_index[j]].img.cols &&
					(*out_dst[j])[k].y <= images_data[m_index[j]].img.rows)
				{

					if (j)
					{

						apap_overlap_mask[m2][m1][k] = true;

						D_matches.emplace_back(images_features[m_index[j]].keypoints.size(), k, 0);    
						images_features_mask[m2][k] = true;
					}
					else
					{
						apap_overlap_mask[m1][m2][k] = true;
						D_matches.emplace_back(k, images_features[m_index[j]].keypoints.size(), 0);  //m2的网格点仿射变换到m1的第k个网格匹配点 m2的特征点数量（也就是说是再添加匹配点，因为标号是数量已经是之前检测出来的范围之外的了） 距离0
						images_features_mask[m1][k] = true;
					}

					images_features[m_index[j]].keypoints.emplace_back((*out_dst[j])[k], 0);  //添加变换后的点作为新的关键点（网格点，变换后）
				}
			}
		}
		//这里是在建立新的图像匹配信息
		pairwise_matches[pm_index].confidence = 2.; /*** need > 1.f ***/  //confidence > 1.f → 才会被认为是 有效边
		pairwise_matches[pm_index].src_img_idx = m1;
		pairwise_matches[pm_index].dst_img_idx = m2;
		pairwise_matches[pm_index].inliers_mask.resize(D_matches.size(), 1);
		pairwise_matches[pm_index].num_inliers = (int)D_matches.size();
		pairwise_matches[pm_index].H = apap_homographies[m1][m2].front();  //front指的是用计算出来的第一个矩阵 /*** for OpenCV findMaxSpanningTree funtion ***/
	}
}

const vector<detail::ImageFeatures> &MultiImages::getImagesFeaturesByMatchingPoints() const  
{

	if (images_features.empty())
	{
		doFeatureMatching();
	}
	return images_features;
}

const vector<detail::MatchesInfo> &MultiImages::getPairwiseMatchesByMatchingPoints() const  //返回的是pairwise_matches，里面存放的是每一对图像的匹配信息，只有人工设置的匹配点，例如
{
	if (pairwise_matches.empty())
	{
		doFeatureMatching();
	}
	return pairwise_matches;
}

const vector<detail::CameraParams> &MultiImages::getCameraParams() const  //主要是计算焦距和3D旋转矩阵处理波浪校正
{
	if (camera_params.empty())
	{
		camera_params.resize(images_data.size());
		/*** Focal Length ***/ 
		const vector<vector<vector<bool>>> &apap_overlap_mask = getAPAPOverlapMask();
		const vector<vector<vector<Mat>>> &apap_homographies = getAPAPHomographies();

		
		vector<Mat> translation_matrix;
		translation_matrix.reserve(images_data.size());
		for (int i = 0; i < images_data.size(); ++i)
		{
			Mat T(3, 3, CV_64FC1);
			T.at<double>(0, 0) = T.at<double>(1, 1) = T.at<double>(2, 2) = 1;
			T.at<double>(0, 2) = images_data[i].img.cols * 0.5;
			T.at<double>(1, 2) = images_data[i].img.rows * 0.5;
			T.at<double>(0, 1) = T.at<double>(1, 0) = T.at<double>(2, 0) = T.at<double>(2, 1) = 0;
			translation_matrix.emplace_back(T);
		}
		
		//通过单应性矩阵计算焦距
		vector<vector<double>> image_focal_candidates;
		image_focal_candidates.resize(images_data.size());
		for (int i = 0; i < images_data.size(); ++i)
		{
			for (int j = 0; j < images_data.size(); ++j)
			{
				for (int k = 0; k < apap_overlap_mask[i][j].size(); ++k)
				{
					if (apap_overlap_mask[i][j][k])
					{
						double f0, f1;
						bool f0_ok, f1_ok;
						Mat H = translation_matrix[j].inv() * apap_homographies[i][j][k] * translation_matrix[i];

						detail::focalsFromHomography(H / H.at<double>(2, 2),  //算出焦距
													 f0, f1, f0_ok, f1_ok);
						if (f0_ok && f1_ok)
						{
							image_focal_candidates[i].emplace_back(f0);  //这里f0是x轴方向的焦距，f1是y轴方向的焦距
							image_focal_candidates[j].emplace_back(f1);
						}
					}
				}
			}
		}

		for (int i = 0; i < camera_params.size(); ++i)  //image size
		{
			if (image_focal_candidates[i].empty())
			{
				camera_params[i].focal = images_data[i].img.cols + images_data[i].img.rows;
			}
			else
			{
				Statistics::getMedianWithoutCopyData(image_focal_candidates[i], camera_params[i].focal);  //就是找到中位数放到focal里
			}
		}
		/********************/
		/*** 3D Rotations ***/
		vector<vector<Mat>> relative_3D_rotations;
		relative_3D_rotations.resize(images_data.size());
		for (int i = 0; i < relative_3D_rotations.size(); ++i)
		{
			relative_3D_rotations[i].resize(images_data.size());
		}

		const vector<detail::ImageFeatures> &images_features = getImagesFeaturesByMatchingPoints(); //貌似这里只有keypoint
		const vector<detail::MatchesInfo> &pairwise_matches = getPairwiseMatchesByMatchingPoints();
		const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();
		for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
		{
			const pair<int, int> &match_pair = images_match_graph_pair_list[i];
			const int &m1 = match_pair.first, &m2 = match_pair.second;
			const int m_index = m1 * (int)images_data.size() + m2;
			const detail::MatchesInfo &matches_info = pairwise_matches[m_index];
			const double &focal1 = camera_params[m1].focal;
			const double &focal2 = camera_params[m2].focal;

			if (matches_info.num_inliers <= 0)
			{
				continue;
			}

			MatrixXd A = MatrixXd::Zero(matches_info.num_inliers * DIMENSION_2D,
										HOMOGRAPHY_VARIABLES_COUNT);


			//就是单应性矩阵乘以点的齐次坐标等于变换后的点的齐次坐标
			for (int j = 0; j < matches_info.num_inliers; ++j)
			{
				Point2d p1 = Point2d(images_features[m1].keypoints[matches_info.matches[j].queryIdx].pt) -
							 Point2d(translation_matrix[m1].at<double>(0, 2), translation_matrix[m1].at<double>(1, 2));
				Point2d p2 = Point2d(images_features[m2].keypoints[matches_info.matches[j].trainIdx].pt) -
							 Point2d(translation_matrix[m2].at<double>(0, 2), translation_matrix[m2].at<double>(1, 2));
				A(2 * j, 0) = p1.x;
				A(2 * j, 1) = p1.y;
				A(2 * j, 2) = focal1;
				A(2 * j, 6) = -p2.x * p1.x / focal2;
				A(2 * j, 7) = -p2.x * p1.y / focal2;
				A(2 * j, 8) = -p2.x * focal1 / focal2;

				A(2 * j + 1, 3) = p1.x;
				A(2 * j + 1, 4) = p1.y;
				A(2 * j + 1, 5) = focal1;
				A(2 * j + 1, 6) = -p2.y * p1.x / focal2;
				A(2 * j + 1, 7) = -p2.y * p1.y / focal2;
				A(2 * j + 1, 8) = -p2.y * focal1 / focal2;
			}
			//求旋转矩阵的核心
			//1. 对矩阵A进行SVD分解 → 2. 取最小奇异值对应的奇异向量 → 
			//3. 重构矩阵 → 4. 用SVD分解投影到SO(3)空间 → 5. 得到正交旋转矩阵
			JacobiSVD<MatrixXd, HouseholderQRPreconditioner> jacobi_svd(A, ComputeThinV);
			MatrixXd V = jacobi_svd.matrixV();

			//获取最小奇异值对应的奇异向量
			Mat R(3, 3, CV_64FC1);
			for (int j = 0; j < V.rows(); ++j)
			{
				R.at<double>(j / 3, j % 3) = V(j, V.rows() - 1);
			}
			//投影到SO(3)空间  这里是为了让上面求出来的矩阵变成一个正交矩阵
			SVD svd(R, SVD::FULL_UV);
			relative_3D_rotations[m1][m2] = svd.u * svd.vt;
		}
		queue<int> que;
		vector<bool> labels(images_data.size(), false);
		const int &center_index = parameter.center_image_index;
		const vector<vector<bool>> &images_match_graph = parameter.getImagesMatchGraph(); //图像匹配关系 配置文件里面的一个图可以和多个图匹配

		que.push(center_index);
		relative_3D_rotations[center_index][center_index] = Mat::eye(3, 3, CV_64FC1);  //单位矩阵

		//以某一张图为基准，把所有其他图片的旋转角度都转换到这个统一的坐标系下。
		while (que.empty() == false)
		{
			int now = que.front();
			que.pop();
			labels[now] = true;
			for (int i = 0; i < images_data.size(); ++i)
			{
				if (labels[i] == false)
				{
					if (images_match_graph[now][i])
					{
						relative_3D_rotations[i][i] = relative_3D_rotations[now][i] * relative_3D_rotations[now][now];
						que.push(i);
					}
					if (images_match_graph[i][now])
					{
						if (!relative_3D_rotations[i][now].empty())
						{
							relative_3D_rotations[i][i] = relative_3D_rotations[i][now].inv() * relative_3D_rotations[now][now];
							que.push(i);
						}
					}
				}
			}
		}
		/********************/
		for (int i = 0; i < camera_params.size(); ++i)
		{
			camera_params[i].aspect = 1;
			camera_params[i].ppx = translation_matrix[i].at<double>(0, 2); //主点也就图像中间的点
			camera_params[i].ppy = translation_matrix[i].at<double>(1, 2);
			camera_params[i].t = Mat::zeros(3, 1, CV_64FC1);
			if (!relative_3D_rotations[i][i].empty())
			{
				camera_params[i].R = relative_3D_rotations[i][i].inv();  //因为前面算的是世界到相机，需要的是相机到世界  大概
				camera_params[i].R.convertTo(camera_params[i].R, CV_32FC1);
			}
			else
			{
				camera_params[i].R = Mat::eye(3, 3, CV_32FC1);
			}
		}

		/*** Global Rotation ***/
		//中心图不变，其它图相对于中心图进行调整
		Mat center_rotation_inv = camera_params[parameter.center_image_index].R.inv();
		for (int i = 0; i < camera_params.size(); ++i)
		{
			camera_params[i].R = center_rotation_inv * camera_params[i].R;
		}
		/* wave correction */
		// 已经对齐好的相机旋转 再微调一次
		// 👉 让整条全景图的地平线更直
		// 👉 减少“像波浪一样上下起伏”的视觉畸变
		if (WAVE_CORRECT != WAVE_X)
		{
			vector<Mat> rotations;
			rotations.reserve(camera_params.size());
			for (int i = 0; i < camera_params.size(); ++i)
			{
				rotations.emplace_back(camera_params[i].R);
			}
			waveCorrect(rotations, ((WAVE_CORRECT == WAVE_H) ? detail::WAVE_CORRECT_HORIZ : detail::WAVE_CORRECT_VERT));
			for (int i = 0; i < camera_params.size(); ++i)
			{
				camera_params[i].R = rotations[i];
			}
		}
		/*******************/
	}
	return camera_params;
}

//<image url="$(ProjectDir)CommentImage\MultiImage_getImagesFeaturesMaskByMatchingPoints1.png" scale="1"/>
const vector<vector<bool>> &MultiImages::getImagesFeaturesMaskByMatchingPoints() const
{
	if (images_features_mask.empty())
	{
		doFeatureMatching();
	}
	return images_features_mask;
}

/// <summary>
/// 获取
/// </summary>
/// <returns></returns>
const vector<vector<vector<bool>>> &MultiImages::getAPAPOverlapMask() const
{
	if (apap_overlap_mask.empty())
	{
		doFeatureMatching();
	}
	return apap_overlap_mask;
}
const vector<vector<vector<Mat>>> &MultiImages::getAPAPHomographies() const
{

	if (apap_homographies.empty())
	{
		doFeatureMatching();
	}
	return apap_homographies;
}

const vector<vector<vector<Point2>>> &MultiImages::getAPAPMatchingPoints() const
{
	if (apap_matching_points.empty())
	{
		doFeatureMatching();
	}
	return apap_matching_points;
}

const vector<vector<InterpolateVertex>> &MultiImages::getInterpolateVerticesOfMatchingPoints() const //每个图每个特征点点处于第几个网格点 和 该网格点4个点的权重.
{
	if (mesh_interpolate_vertex_of_matching_pts.empty())
	{

		mesh_interpolate_vertex_of_matching_pts.resize(images_data.size());
		// images_features[m1] 放m1自己的网格点加上扭曲的m2网格点;images_features[m2] 放m2自己的网格点加上扭曲的m1网格点;
		const vector<detail::ImageFeatures> &images_features = getImagesFeaturesByMatchingPoints();
		for (int i = 0; i < mesh_interpolate_vertex_of_matching_pts.size(); ++i)
		{
			// 第i张图
			mesh_interpolate_vertex_of_matching_pts[i].reserve(images_features[i].keypoints.size()); //第i张图的关键点数量
			for (int j = 0; j < images_features[i].keypoints.size(); ++j)
			{
				// 算出 第i张图像的每个点处于第几个网格点 和 该网格点4个点的权重（根据距离特征点距离（包括人工的和非人工的））.
				mesh_interpolate_vertex_of_matching_pts[i].emplace_back(images_data[i].mesh_2d->getInterpolateVertex(images_features[i].keypoints[j].pt)); //pt传进去的是坐标
			}
		}
	}
	return mesh_interpolate_vertex_of_matching_pts;
}

const vector<int> &MultiImages::getImagesVerticesStartIndex() const  //计算在一个“大数组”（存储了所有图像网格顶点）中，每一张图像的顶点数据是从哪个位置（索引）开始的。
{
	if (images_vertices_start_index.empty())
	{
		images_vertices_start_index.reserve(images_data.size());
		int index = 0;
		for (int i = 0; i < images_data.size(); ++i)
		{
			images_vertices_start_index.emplace_back(index);
			index += images_data[i].mesh_2d->getVertices().size() * DIMENSION_2D;
		}
	}
	return images_vertices_start_index;
}

const vector<SimilarityElements> &MultiImages::getImagesSimilarityElements(const enum GLOBAL_ROTATION_METHODS &_global_rotation_method) const  //返回的result有焦距比和旋转角度
{
	const vector<vector<SimilarityElements> *> &images_similarity_elements = {
		&images_similarity_elements_2D, &images_similarity_elements_3D};
	vector<SimilarityElements> &result = *images_similarity_elements[_global_rotation_method];
	if (result.empty())
	{
		result.reserve(images_data.size());
		const vector<detail::CameraParams> &camera_params = getCameraParams();

		for (int i = 0; i < images_data.size(); ++i)
		{
			result.emplace_back(fabs(camera_params[parameter.center_image_index].focal / camera_params[i].focal),
								-getEulerZXYRadians<float>(camera_params[i].R)[2]);  //这里取到的是Y轴的旋转角度
		}

		// 先把旋转角度都减去中心图的旋转角度
		double rotate_theta = parameter.center_image_rotation_angle;
		for (int i = 0; i < images_data.size(); ++i)
		{
			double a = (result[i].theta - rotate_theta) * 180 / M_PI;
			result[i].theta = normalizeAngle(a) * M_PI / 180;
		}

		const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();
		const vector<vector<pair<double, double>>> &images_relative_rotation_range = getImagesRelativeRotationRange();

		switch (_global_rotation_method)
		{
		case GLOBAL_ROTATION_2D_METHOD:   //算一个全局的2D旋转角度
		{
			class RotationNode
			{
			public:
				int index, parent;
				RotationNode(const int _index, const int _parent)
				{
					index = _index, parent = _parent;
				}

			private:
			};

			const double TOLERANT_THETA = TOLERANT_ANGLE * M_PI / 180;
			vector<pair<int, double>> theta_constraints;
			vector<bool> decided(images_data.size(), false);
			vector<RotationNode> priority_que;
			theta_constraints.emplace_back(parameter.center_image_index, result[parameter.center_image_index].theta);
			decided[parameter.center_image_index] = true;
			priority_que.emplace_back(parameter.center_image_index, -1);
			const vector<vector<bool>> &images_match_graph = parameter.getImagesMatchGraph();
			while (priority_que.empty() == false)
			{
				RotationNode node = priority_que.front();
				priority_que.erase(priority_que.begin());
				if (!decided[node.index])
				{
					decided[node.index] = true;
					result[node.index].theta = result[node.parent].theta + getImagesMinimumLineDistortionRotation(node.parent, node.index);
				}
				for (int i = 0; i < decided.size(); ++i)
				{
					if (!decided[i])
					{
						const int e[EDGE_VERTEX_SIZE] = {node.index, i};
						for (int j = 0; j < EDGE_VERTEX_SIZE; ++j)
						{
							if (images_match_graph[e[j]][e[!j]])
							{
								RotationNode new_node(i, node.index);
								if (isRotationInTheRange<double>(0, result[node.index].theta + images_relative_rotation_range[node.index][i].first - TOLERANT_THETA,
																 result[node.index].theta + images_relative_rotation_range[node.index][i].second + TOLERANT_THETA))
								{
									priority_que.insert(priority_que.begin(), new_node);
									result[i].theta = 0;
									decided[i] = true;
									theta_constraints.emplace_back(i, 0);
								}
								else
								{
									priority_que.emplace_back(new_node);
								}
								break;
							}
						}
					}
				}
			}

			const int equations_count = (int)(images_match_graph_pair_list.size() + theta_constraints.size()) * DIMENSION_2D;
			SparseMatrix<double> A(equations_count, images_data.size() * DIMENSION_2D);
			VectorXd b = VectorXd::Zero(equations_count);
			vector<Triplet<double>> triplets;
			triplets.reserve(theta_constraints.size() * 2 + images_match_graph_pair_list.size() * 6);

			int equation = 0;
			for (int i = 0; i < theta_constraints.size(); ++i)
			{
				triplets.emplace_back(equation, DIMENSION_2D * theta_constraints[i].first, STRONG_CONSTRAINT);
				triplets.emplace_back(equation + 1, DIMENSION_2D * theta_constraints[i].first + 1, STRONG_CONSTRAINT);
				b[equation] = STRONG_CONSTRAINT * cos(theta_constraints[i].second);
				b[equation + 1] = STRONG_CONSTRAINT * sin(theta_constraints[i].second);
				equation += DIMENSION_2D;
			}
			for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
			{
				const pair<int, int> &match_pair = images_match_graph_pair_list[i];
				const int &m1 = match_pair.first, &m2 = match_pair.second;
				const FLOAT_TYPE &MLDR_theta = getImagesMinimumLineDistortionRotation(m1, m2);
				triplets.emplace_back(equation, DIMENSION_2D * m1, cos(MLDR_theta));
				triplets.emplace_back(equation, DIMENSION_2D * m1 + 1, -sin(MLDR_theta));
				triplets.emplace_back(equation, DIMENSION_2D * m2, -1);
				triplets.emplace_back(equation + 1, DIMENSION_2D * m1, sin(MLDR_theta));
				triplets.emplace_back(equation + 1, DIMENSION_2D * m1 + 1, cos(MLDR_theta));
				triplets.emplace_back(equation + 1, DIMENSION_2D * m2 + 1, -1);
				equation += DIMENSION_2D;
			}
			assert(equation == equations_count);
			A.setFromTriplets(triplets.begin(), triplets.end());
			LeastSquaresConjugateGradient<SparseMatrix<double>> lscg(A);

			VectorXd x = lscg.solve(b);

			for (int i = 0; i < images_data.size(); ++i)
			{
				result[i].theta = atan2(x[DIMENSION_2D * i + 1], x[DIMENSION_2D * i]);
			}
		}
		break;
		case GLOBAL_ROTATION_3D_METHOD:
		{
			const int equations_count = (int)images_match_graph_pair_list.size() * DIMENSION_2D + DIMENSION_2D;
			SparseMatrix<double> A(equations_count, images_data.size() * DIMENSION_2D);
			VectorXd b = VectorXd::Zero(equations_count);
			vector<Triplet<double>> triplets;
			triplets.reserve(images_match_graph_pair_list.size() * 6 + DIMENSION_2D);

			b[0] = STRONG_CONSTRAINT * cos(result[parameter.center_image_index].theta);
			b[1] = STRONG_CONSTRAINT * sin(result[parameter.center_image_index].theta);
			triplets.emplace_back(0, DIMENSION_2D * parameter.center_image_index, STRONG_CONSTRAINT);
			triplets.emplace_back(1, DIMENSION_2D * parameter.center_image_index + 1, STRONG_CONSTRAINT);
			int equation = DIMENSION_2D;
			for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
			{
				const pair<int, int> &match_pair = images_match_graph_pair_list[i];
				const int &m1 = match_pair.first, &m2 = match_pair.second;
				const double guess_theta = result[m2].theta - result[m1].theta;
				FLOAT_TYPE decision_theta, weight;
				if (isRotationInTheRange(guess_theta,
										 images_relative_rotation_range[m1][m2].first,
										 images_relative_rotation_range[m1][m2].second))
				{
					decision_theta = guess_theta;
					weight = LAMBDA_GAMMA;
				}
				else
				{
					decision_theta = getImagesMinimumLineDistortionRotation(m1, m2);
					weight = 1;
				}
				triplets.emplace_back(equation, DIMENSION_2D * m1, weight * cos(decision_theta));
				triplets.emplace_back(equation, DIMENSION_2D * m1 + 1, weight * -sin(decision_theta));
				triplets.emplace_back(equation, DIMENSION_2D * m2, -weight);
				triplets.emplace_back(equation + 1, DIMENSION_2D * m1, weight * sin(decision_theta));
				triplets.emplace_back(equation + 1, DIMENSION_2D * m1 + 1, weight * cos(decision_theta));
				triplets.emplace_back(equation + 1, DIMENSION_2D * m2 + 1, -weight);

				equation += DIMENSION_2D;
			}
			assert(equation == equations_count);
			A.setFromTriplets(triplets.begin(), triplets.end());
			LeastSquaresConjugateGradient<SparseMatrix<double>> lscg(A);
			VectorXd x = lscg.solve(b);

			for (int i = 0; i < images_data.size(); ++i)
			{
				result[i].theta = atan2(x[DIMENSION_2D * i + 1], x[DIMENSION_2D * i]);
			}
		}
		break;
		default:
			printError("F(getImagesSimilarityElements) NISwGSP_ROTATION_METHOD");
			break;
		}
	}
	return result;
}

const vector<vector<pair<double, double>>> &MultiImages::getImagesRelativeRotationRange() const  //计算了每对图像的每个网格和变化后的网格之间的局部旋转角度，然后推断出“图 m1 相对于图 m2 的旋转角度 θ₁₂ 的合法区间”
{
	if (images_relative_rotation_range.empty())
	{
		images_relative_rotation_range.resize(images_data.size());
		for (int i = 0; i < images_relative_rotation_range.size(); ++i)
		{
			images_relative_rotation_range[i].resize(images_relative_rotation_range.size(), make_pair(0, 0));
		}
		const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();
		const vector<vector<vector<bool>>> &apap_overlap_mask = getAPAPOverlapMask();
		const vector<vector<vector<Point2>>> &apap_matching_points = getAPAPMatchingPoints();

		for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
		{
			const pair<int, int> &match_pair = images_match_graph_pair_list[i];
			const int &m1 = match_pair.first, &m2 = match_pair.second;
			const vector<Edge> &m1_edges = images_data[m1].mesh_2d->getEdges();
			const vector<Edge> &m2_edges = images_data[m2].mesh_2d->getEdges();

			const vector<const vector<Edge> *> &edges = {&m1_edges, &m2_edges};

			const vector<pair<int, int>> pair_index = {make_pair(m1, m2), make_pair(m2, m1)};
			const vector<pair<const vector<Point2> *, const vector<Point2> *>> &vertices_pair = {
				make_pair(&images_data[m1].mesh_2d->getVertices(), &apap_matching_points[m1][m2]),
				make_pair(&images_data[m2].mesh_2d->getVertices(), &apap_matching_points[m2][m1])};
			vector<double> positive, negative;
			const vector<bool> sign_mapping = {false, true, true, false};

			for (int j = 0; j < edges.size(); ++j)
			{
				for (int k = 0; k < edges[j]->size(); ++k)
				{
					const Edge &e = (*edges[j])[k];  //遍历j图的所有边
					const auto &current_mask = apap_overlap_mask[pair_index[j].first][pair_index[j].second];
					// 检查 mask 的尺寸是否足够访问 e.indices[0] 和 e.indices[1]
					if (e.indices[0] < current_mask.size() && e.indices[1] < current_mask.size() &&
						current_mask[e.indices[0]] && current_mask[e.indices[1]])
					{
						//这里是那个！local similarity
						const Point2d a = (*vertices_pair[j].first)[e.indices[0]] - (*vertices_pair[j].first)[e.indices[1]];
						const Point2d b = (*vertices_pair[j].second)[e.indices[0]] - (*vertices_pair[j].second)[e.indices[1]];
						const double theta = acos(a.dot(b) / (norm(a) * norm(b)));  //计算夹角  arccos
						const double direction = a.x * b.y - a.y * b.x;  //叉积  可以用来夹角旋转方向判断方向
						// | direction | 含义                |
						// | --------- | ----------------- |
						// | `> 0`     | 从 a 到 b 是 **逆时针** |
						// | `< 0`     | 从 a 到 b 是 **顺时针** |
						// | `= 0`     | 共线                |

						//(0,1)*2 + (0,1)
						int map = ((direction > 0) << 1) + j;
						if (sign_mapping[map])
						{
							positive.emplace_back(theta);
						}
						else
						{
							negative.emplace_back(-theta);
						}
					}
				}
			}
			sort(positive.begin(), positive.end());
			sort(negative.begin(), negative.end());


			//从一堆局部边的旋转角度 θ 中，
			// 推断“图 m1 相对于图 m2 的旋转角度 θ₁₂ 的合法区间”
			// 而且要正确处理 2π 环绕问题

			//就是说解决这么一个问题  例如 5° 和 355° 其实是很接近的  但是直接用数值比较就会出错，你看两个角度平均值是180°，这肯定是不对的，如果直接用355-5=350°，也不对
			// 所以要判断这个区间是不是被2π切断了
			if (positive.empty() == false && negative.empty() == false)
			{
				if (positive.back() - negative.front() < M_PI)  //角度区间是不是“被 2π 切断了”  什么意思
				{
					images_relative_rotation_range[m1][m2].first = negative.front() + 2 * M_PI;
					images_relative_rotation_range[m1][m2].second = positive.back() + 2 * M_PI;
					images_relative_rotation_range[m2][m1].first = 2 * M_PI - positive.back();
					images_relative_rotation_range[m2][m1].second = 2 * M_PI - negative.front();
				}
				else
				{
					images_relative_rotation_range[m1][m2].first = positive.front();
					images_relative_rotation_range[m1][m2].second = negative.back() + 2 * M_PI;
					images_relative_rotation_range[m2][m1].first = -negative.back();
					images_relative_rotation_range[m2][m1].second = 2 * M_PI - positive.front();
				}
			}
			else if (positive.empty() == false)
			{
				images_relative_rotation_range[m1][m2].first = positive.front();
				images_relative_rotation_range[m1][m2].second = positive.back();
				images_relative_rotation_range[m2][m1].first = 2 * M_PI - positive.back();
				images_relative_rotation_range[m2][m1].second = 2 * M_PI - positive.front();
			}
			else if (negative.empty() == false)
			{
				images_relative_rotation_range[m1][m2].first = negative.front() + 2 * M_PI;
				images_relative_rotation_range[m1][m2].second = negative.back() + 2 * M_PI;
				images_relative_rotation_range[m2][m1].first = -negative.back();
				images_relative_rotation_range[m2][m1].second = -negative.front();
			}
		}
	}
	return images_relative_rotation_range;
}

FLOAT_TYPE MultiImages::getImagesMinimumLineDistortionRotation(const int _from, const int _to) const
{
	if (images_minimum_line_distortion_rotation.empty())
	{
		images_minimum_line_distortion_rotation.resize(images_data.size());
		for (int i = 0; i < images_minimum_line_distortion_rotation.size(); ++i)
		{
			images_minimum_line_distortion_rotation[i].resize(images_data.size(), FLT_MAX);
		}
	}
	if (images_minimum_line_distortion_rotation[_from][_to] == FLT_MAX)
	{

		const vector<LineData> &from_lines = images_data[_from].getLines();

		const vector<LineData> &to_lines = images_data[_to].getLines();

		const vector<Point2> &from_project = getImagesLinesProject(_from, _to);

		const vector<Point2> &to_project = getImagesLinesProject(_to, _from);

		const vector<const vector<LineData> *> &lines = {&from_lines, &to_lines};

		const vector<const vector<Point2> *> &projects = {&from_project, &to_project};
		const vector<int> &img_indices = {_to, _from};
		const vector<int> sign_mapping = {-1, 1, 1, -1};

		vector<pair<double, double>> theta_weight_pairs;
		for (int i = 0; i < lines.size(); ++i)
		{
			const int &rows = images_data[img_indices[i]].img.rows;
			const int &cols = images_data[img_indices[i]].img.cols;
			const vector<pair<Point2, Point2>> &boundary_edgs = {
				make_pair(Point2(0, 0), Point2(cols, 0)),
				make_pair(Point2(cols, 0), Point2(cols, rows)),
				make_pair(Point2(cols, rows), Point2(0, rows)),
				make_pair(Point2(0, rows), Point2(0, 0))};
			for (int j = 0; j < lines[i]->size(); ++j)
			{

				const Point2 &p1 = (*projects[i])[EDGE_VERTEX_SIZE * j];

				const Point2 &p2 = (*projects[i])[EDGE_VERTEX_SIZE * j + 1];
				const bool p1_in_img = (p1.x >= 0 && p1.x <= cols && p1.y >= 0 && p1.y <= rows);
				const bool p2_in_img = (p2.x >= 0 && p2.x <= cols && p2.y >= 0 && p2.y <= rows);

				const bool p_in_img[EDGE_VERTEX_SIZE] = {p1_in_img, p2_in_img};

				Point2 p[EDGE_VERTEX_SIZE] = {p1, p2};

				if (!p1_in_img || !p2_in_img)
				{
					vector<double> scales;
					for (int k = 0; k < boundary_edgs.size(); ++k)
					{
						double s1;
						if (isEdgeIntersection(p1, p2, boundary_edgs[k].first, boundary_edgs[k].second, &s1))
						{
							scales.emplace_back(s1);
						}
					}
					assert(scales.size() <= EDGE_VERTEX_SIZE);
					if (scales.size() == EDGE_VERTEX_SIZE)
					{
						assert(!p1_in_img && !p2_in_img);
						if (scales.front() > scales.back())
						{
							iter_swap(scales.begin(), scales.begin() + 1);
						}
						for (int k = 0; k < scales.size(); ++k)
						{
							p[k] = p1 + scales[k] * (p2 - p1);
						}
					}
					else if (!scales.empty())
					{
						for (int k = 0; k < EDGE_VERTEX_SIZE; ++k)
						{
							if (!p_in_img[k])
							{
								p[k] = p1 + scales.front() * (p2 - p1);
							}
						}
					}
					else
					{
						continue;
					}
				}

				const Point2d a = (*lines[i])[j].data[1] - (*lines[i])[j].data[0];

				const Point2d b = p2 - p1;

				const double theta = acos(a.dot(b) / (norm(a) * norm(b)));
				const double direction = a.x * b.y - a.y * b.x;
				const int map = ((direction > 0) << 1) + i;
				const double b_length_2 = sqrt(b.x * b.x + b.y * b.y);

				theta_weight_pairs.emplace_back(theta * sign_mapping[map],
												(*lines[i])[j].length * (*lines[i])[j].width * b_length_2);
			}
		}
		Point2 dir(0, 0);
		for (int i = 0; i < theta_weight_pairs.size(); ++i)
		{
			const double &theta = theta_weight_pairs[i].first;
			dir += (theta_weight_pairs[i].second * Point2(cos(theta), sin(theta)));
		}

		images_minimum_line_distortion_rotation[_from][_to] = acos(dir.x / (norm(dir))) * (dir.y > 0 ? 1 : -1);
		images_minimum_line_distortion_rotation[_to][_from] = -images_minimum_line_distortion_rotation[_from][_to];
	}
	return images_minimum_line_distortion_rotation[_from][_to];
}

const vector<Point2> &MultiImages::getImagesLinesProject(const int _from, const int _to) const
{
	if (images_lines_projects.empty())
	{
		images_lines_projects.resize(images_data.size());
		for (int i = 0; i < images_lines_projects.size(); ++i)
		{
			images_lines_projects[i].resize(images_data.size());
		}
	}
	if (images_lines_projects[_from][_to].empty())
	{
		const vector<vector<vector<Point2>>> &feature_matches = getFeatureMatches();

		const vector<LineData> &lines = images_data[_from].getLines();
		vector<Point2> points, project_points;
		points.reserve(lines.size() * EDGE_VERTEX_SIZE);
		for (int i = 0; i < lines.size(); ++i)
		{
			for (int j = 0; j < EDGE_VERTEX_SIZE; ++j)
			{
				points.emplace_back(lines[i].data[j]);
			}
		}
		vector<Mat> not_be_used;

		APAP_Stitching::apap_project(feature_matches[_from][_to], feature_matches[_to][_from], points, images_lines_projects[_from][_to], not_be_used);
	}
	return images_lines_projects[_from][_to];
}

const vector<Mat> &MultiImages::getImages() const
{
	if (images.empty())
	{
		images.reserve(images_data.size());
		for (int i = 0; i < images_data.size(); ++i)
		{
			images.emplace_back(images_data[i].img);
		}
	}
	return images;
}

class dijkstraNode
{
public:
	int from, pos;
	double dis;
	dijkstraNode(const int &_from,
				 const int &_pos,
				 const double &_dis) : from(_from), pos(_pos), dis(_dis)  //成员初始化列表  等价于但好于from=_from;pos=_pos;dis=_dis;  因为这样不会调用默认构造函数再赋值
	{
	}
	//为什么要写成「反着」的？ priority_queue<T> 默认是大顶堆，堆顶元素最大。而我们需要的是小顶堆，堆顶元素最小。所以这里要反着写。
	bool operator<(const dijkstraNode &rhs) const
	{
		return dis > rhs.dis;
	}
};

const vector<vector<double>> &MultiImages::getImagesGridSpaceMatchingPointsWeight(const double _global_weight_gamma) const  //images_polygon_space_matching_pts_weight 如果是之前doFeature成功的那么第i副图的那个网格点被用到了就权重为0，否则根据和最近的被用到的网格点距离来设置权重（实际上不是最近被用到，反正代码很乱）
{
	if (_global_weight_gamma && images_polygon_space_matching_pts_weight.empty())
	{
		images_polygon_space_matching_pts_weight.resize(images_data.size());
		const vector<vector<bool>> &images_features_mask = getImagesFeaturesMaskByMatchingPoints();  //第几幅图的第几个网格点被拿去匹配了
		const vector<vector<InterpolateVertex>> &mesh_interpolate_vertex_of_matching_pts = getInterpolateVerticesOfMatchingPoints(); //判断特征点属于哪个网格，且设置网格点权重
		//
		for (int i = 0; i < images_polygon_space_matching_pts_weight.size(); ++i)
		{ // 图像个数,遍历每个图像
			const int polygons_count = (int)images_data[i].mesh_2d->getPolygonsIndices().size();  //每个图像的网格点数量
			vector<bool> polygons_has_matching_pts(polygons_count, false);

			//是将哪些网格点被用到了记录下来，但有点问题mesh_interpolate_vertex_of_matching_pts是按特征点来的，而不是网格点来的
			for (int j = 0; j < images_features_mask[i].size(); ++j) //网格点数量
			{
				if (images_features_mask[i][j])//就是第几个网格点被用到了 polygons_has_matching_pts【】 记录哪些网格点被用到了	
				{
					polygons_has_matching_pts[mesh_interpolate_vertex_of_matching_pts[i][j].polygon] = true;
				}
			}
			images_polygon_space_matching_pts_weight[i].reserve(polygons_count);

			priority_queue<dijkstraNode> que;//最后里面存储的 匹配成功的网格点djikstraNode节点是j，j，0，匹配没成功的点是记录的是当前点和邻居节点的距离

			//将参与到匹配的网格点放入que中 并且设置初始权重为0，其他网格点权重为FLT_MAX
			for (int j = 0; j < polygons_has_matching_pts.size(); ++j)
			{
				if (polygons_has_matching_pts[j])
				{
					polygons_has_matching_pts[j] = false;
					images_polygon_space_matching_pts_weight[i].emplace_back(0);
					que.push(dijkstraNode(j, j, 0));
				}
				else
				{
					images_polygon_space_matching_pts_weight[i].emplace_back(FLT_MAX);
				}
			}
			const vector<Indices> &polygons_neighbors = images_data[i].mesh_2d->getPolygonsNeighbors();  //获取当前网格的邻居网格索引
			const vector<Point2> &polygons_center = images_data[i].mesh_2d->getPolygonsCenter();  //获取网格中心点

			//然后根据 邻居点的中心点距离和当前点的中心点距离 对这些点的没参与匹配的邻居点 进行松弛操作
			while (que.empty() == false)
			{
				const dijkstraNode now = que.top();
				const int index = now.pos;
				que.pop();
				if (polygons_has_matching_pts[index] == false)
				{
					polygons_has_matching_pts[index] = true;
					for (int j = 0; j < polygons_neighbors[index].indices.size(); ++j)  //遍历没处理过的邻居点
					{
						const int n = polygons_neighbors[index].indices[j];
						if (polygons_has_matching_pts[n] == false)
						{
							const double dis = norm(polygons_center[n] - polygons_center[now.from]);
							if (images_polygon_space_matching_pts_weight[i][n] > dis)
							{
								images_polygon_space_matching_pts_weight[i][n] = dis;
								que.push(dijkstraNode(now.from, n, dis));
							}
						}
					}
				}
			}
			
			const double normalize_inv = 1. / norm(Point2i(images_data[i].img.cols, images_data[i].img.rows));
			for (int j = 0; j < images_polygon_space_matching_pts_weight[i].size(); ++j)
			{
				images_polygon_space_matching_pts_weight[i][j] = images_polygon_space_matching_pts_weight[i][j] * normalize_inv;
			}
		}
	}
	return images_polygon_space_matching_pts_weight;
}

void MultiImages::initialFeaturePairsSpace() const  //feature_pairs分配空间（图片数量*图片数量）
{
	feature_pairs.resize(images_data.size());
	for (int i = 0; i < images_data.size(); ++i)
	{
		feature_pairs[i].resize(images_data.size());
	}
}

void MultiImages::initialRansacDiffPairs() const  //给ransacDiff、ransacAvgDiff、ransacDiffWeight分配空间 （图片数量*图片数量）
{
	ransacDiff.resize(images_data.size());
	for (int i = 0; i < images_data.size(); ++i)
	{
		ransacDiff[i].resize(images_data.size());
	}
	ransacAvgDiff.resize(images_data.size());
	for (int i = 0; i < images_data.size(); ++i)
	{
		ransacAvgDiff[i].resize(images_data.size());
	}
	ransacDiffWeight.resize(images_data.size());
	for (int i = 0; i < images_data.size(); ++i)
	{
		ransacDiffWeight[i].resize(images_data.size());
	}
}

void MultiImages::saveHomography(const Mat& H, int idx) const//[add]
{
    string filename = format("homography/H_%04d.yml", idx);
    FileStorage fs(filename, FileStorage::WRITE);
    fs << "H" << H;
    fs.release();
}

const vector<vector<vector<pair<int, int>>>> &MultiImages::getFeaturePairs() const  //返回的是挑选过的特征点对索引
{
	if (feature_pairs.empty())
	{
		initialFeaturePairsSpace();
		const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();
		for (int i = 0; i < images_match_graph_pair_list.size(); ++i) //对每对匹配的图像，找到用匹配点的索引找到匹配点X，Y，然后用RANSAC
		{
			//匹配点索引转话成匹配点坐标
			const pair<int, int> &match_pair = images_match_graph_pair_list[i];
			const vector<pair<int, int>> &initial_indices = getInitialFeaturePairs(match_pair);  //找到匹配点
			const vector<Point2> &m1_fpts = images_data[match_pair.first].getFeaturePoints();
			const vector<Point2> &m2_fpts = images_data[match_pair.second].getFeaturePoints();
			vector<Point2> X, Y;
			X.reserve(initial_indices.size());
			Y.reserve(initial_indices.size());
			for (int j = 0; j < initial_indices.size(); ++j)
			{
				const pair<int, int> it = initial_indices[j];
				X.emplace_back(m1_fpts[it.first]);
				Y.emplace_back(m2_fpts[it.second]);
			}

			if (X.size() < HOMOGRAPHY_MODEL_MIN_POINTS || Y.size() < HOMOGRAPHY_MODEL_MIN_POINTS)
			{
				cout << "[INFO] Skipping image pair due to insufficient feature matches." << endl;
				continue;
			}

			//匹配点之间的
			vector<pair<int, int>> &result = feature_pairs[match_pair.first][match_pair.second];  //两个指针连一起了
			result = getFeaturePairsBySequentialRANSAC(match_pair, X, Y, initial_indices);
			saveHomography(H_list.back(), i);  //[add]
			assert(result.empty() == false);
		}

		generateRansacDiffWeight(images_match_graph_pair_list);
	}
	return feature_pairs;  
}


const vector<vector<vector<Point2>>> &MultiImages::getFeatureMatches() const //返回的是挑选过的特征点对坐标 是一个三维的vector，feature_matches[m1][m2][j]表示的是i图像对j图像匹配的第j个特征点坐标
{
	if (feature_matches.empty())
	{
		const vector<vector<vector<pair<int, int>>>> &feature_pairs = getFeaturePairs();

		const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();

		feature_matches.resize(images_data.size());
		for (int i = 0; i < images_data.size(); ++i) //每个图都分配特征匹配空间
		{
			feature_matches[i].resize(images_data.size());
		}
		for (int i = 0; i < images_match_graph_pair_list.size(); ++i)  //每一对匹配图像将索引转化成真实的特征点坐标
		{
			const pair<int, int> &match_pair = images_match_graph_pair_list[i];
			const int &m1 = match_pair.first, &m2 = match_pair.second;
			feature_matches[m1][m2].reserve(feature_pairs[m1][m2].size());
			feature_matches[m2][m1].reserve(feature_pairs[m1][m2].size());
			const vector<Point2> &m1_fpts = images_data[m1].getFeaturePoints();
			const vector<Point2> &m2_fpts = images_data[m2].getFeaturePoints();
			for (int j = 0; j < feature_pairs[m1][m2].size(); ++j)
			{
				feature_matches[m1][m2].emplace_back(m1_fpts[feature_pairs[m1][m2][j].first]);
				feature_matches[m2][m1].emplace_back(m2_fpts[feature_pairs[m1][m2][j].second]);
			}
		}
	}
	return feature_matches;
}

vector<pair<int, int>> MultiImages::getFeaturePairsBySequentialRANSAC(const pair<int, int> &_match_pair, //最后返回的时精心挑选过的内点索引，；图像匹配对，特征点X，Y，特征点索引
																	  const vector<Point2> &_X,
																	  const vector<Point2> &_Y,
																	  const vector<pair<int, int>> &_initial_indices) const
{
	initialRansacDiffPairs();

	const int GLOBAL_MAX_ITERATION = log(1 - OPENCV_DEFAULT_CONFIDENCE) / log(1 - pow(GLOBAL_TRUE_PROBABILITY, HOMOGRAPHY_MODEL_MIN_POINTS));  //根据RANSAC理论，自动计算保证置信度下的最大迭代次数，log(1 - 置信度) / log(1 - (内点概率的N次方))
	vector<char> final_mask(_initial_indices.size(), 0);  //用于标记哪些点是内点，会在下面findHomography中被更新


	Mat H(3, 3, CV_64F);  //创建3x3矩阵H，元素类型为64位浮点数
	if (_X.size() >= HOMOGRAPHY_MODEL_MIN_POINTS && _Y.size() >= HOMOGRAPHY_MODEL_MIN_POINTS)
	{
		H = findHomography(_X, _Y, RANSAC, parameter.global_homography_max_inliers_dist, final_mask, GLOBAL_MAX_ITERATION);  //[key] Homography
		updataRansacDiff(_match_pair, _X, _Y, final_mask, H);
		H_list.push_back(H);  //[add]
	}  

	vector<Point2> tmp_X = _X, tmp_Y = _Y;

	vector<int> mask_indices(_initial_indices.size(), 0);  //
	for (int i = 0; i < mask_indices.size(); ++i)
	{
		mask_indices[i] = i;
	}

	while (tmp_X.size() >= HOMOGRAPHY_MODEL_MIN_POINTS &&
		   parameter.local_homogrpahy_max_inliers_dist < parameter.global_homography_max_inliers_dist)   //这里是在进一步寻找重投影误差更小的内点，然后将点放入到final_mask中
	{

		const int LOCAL_MAX_ITERATION = log(1 - OPENCV_DEFAULT_CONFIDENCE) / log(1 - pow(LOCAL_TRUE_PROBABILITY, HOMOGRAPHY_MODEL_MIN_POINTS)); //[fixMe] 数值都是固定的，可优化
		vector<Point2> next_X, next_Y;
		vector<char> mask(tmp_X.size(), 0);

		if (tmp_X.size() >= HOMOGRAPHY_MODEL_MIN_POINTS && tmp_Y.size() >= HOMOGRAPHY_MODEL_MIN_POINTS)
		{
			H = findHomography(tmp_X, tmp_Y, RANSAC, parameter.local_homogrpahy_max_inliers_dist, mask, LOCAL_MAX_ITERATION);
			updataRansacDiff(_match_pair, tmp_X, tmp_Y, mask, H);
		}
		else
		{
			std::cout << "[INFO] Not enough points for homography. Using Identity matrix." << endl;
			continue;
		}

		int inliers_count = 0;
		for (int i = 0; i < mask.size(); ++i)
		{
			// true为inlier
			if (mask[i])
			{
				++inliers_count;
			}
		}
		if (inliers_count < parameter.local_homography_min_features_count)
		{
			std::cout << "[INFO] Not enough points for local_homography." << endl;
			break;
		}
		for (int i = 0, shift = -1; i < mask.size(); ++i)
		{
			if (mask[i])
			{
				final_mask[mask_indices[i]] = 1;
			}
			else
			{
				next_X.emplace_back(tmp_X[i]);
				next_Y.emplace_back(tmp_Y[i]);
				mask_indices[++shift] = mask_indices[i];
			}
		}

	#ifndef DP_NO_LOG
		cout << "Local true Probabiltiy = " << next_X.size() / (float)tmp_X.size() << endl;
	#endif
			tmp_X = next_X;
			tmp_Y = next_Y;
	}

	vector<pair<int, int>> result;
	for (int i = 0; i < final_mask.size(); ++i)
	{
		if (final_mask[i])
		{
			result.emplace_back(_initial_indices[i]);
		}
	}
	double ransacDst = generateRansacAvgDiff(_match_pair);
#ifndef DP_NO_LOG
	cout << "Global true Probabiltiy = " << result.size() / (float)_initial_indices.size() << endl;
#endif
	return result;
}

void MultiImages::updataRansacDiff(const pair<int, int> &_index_pair, const vector<Point2> srcPoints, const vector<Point2> dstPoints, const vector<char> final_mask, const Mat H) const  //计算了一下内点和外点在使用全局单应性变化后与目标点之间的距离，将距离输入到ransacDiff，把结果输出到./RansacDst文件夹下的txt文件
{
	vector<double> *diffList = &ransacDiff[_index_pair.first][_index_pair.second];
	ofstream mycout(txtName + to_string(_index_pair.first) + "_" + to_string(_index_pair.second) + ".txt", ios::app);
	mycout << "****************" << endl;
	for (int i = 0; i < final_mask.size(); i++)
	{
		char isIn = final_mask[i];
		Point2 pointSrc, pointTransDst, pointDst;
		if (isIn == 1)
		{
			pointSrc = srcPoints[i];
			pointDst = dstPoints[i];
			pointTransDst = applyTransform3x3(pointSrc.x, pointSrc.y, H);
			Point2 d = pointTransDst - pointDst;
			double dst = sqrt(d.x * d.x + d.y * d.y);
			diffList->emplace_back(dst);
			mycout << dst << "," << 1 << endl;
		}
		else
		{
			pointSrc = srcPoints[i];
			pointDst = dstPoints[i];
			pointTransDst = applyTransform3x3(pointSrc.x, pointSrc.y, H);
			Point2 d = pointTransDst - pointDst;
			double dst = sqrt(d.x * d.x + d.y * d.y);
			mycout << dst << "," << 0 << endl;
		}
	}
	mycout.close();
}

double MultiImages::generateRansacAvgDiff(const pair<int, int> &_index_pair) const  //计算内点的重投影误差的均值，然后写入到./RansacDst
{     
	vector<double> diffList = ransacDiff[_index_pair.first][_index_pair.second];
	double sum = 0, avg;
	for (int i = 0; i < diffList.size(); i++)
	{
		sum += diffList[i];
	}
	avg = sum / diffList.size();
	ransacAvgDiff[_index_pair.first][_index_pair.second] = avg;
#ifndef DP_NO_LOG
	ofstream mycout(txtName + to_string(_index_pair.first) + "_" + to_string(_index_pair.second) + ".txt", ios::app);
	mycout << "********avg********" << endl;
	mycout << avg << endl;
	mycout.close();
#endif
	return avg;
}

void MultiImages::generateRansacDiffWeight(vector<pair<int, int>> pairList) const  //计算利用图像之间的点的重投影误差均值计算权重，然后写入到./RansacDst
{
	vector<double> avgDiffs;
	double sumWeight = 0;
	for (int i = 0; i < pairList.size(); ++i)
	{
		const pair<int, int> &match_pair = pairList[i];
		avgDiffs.emplace_back(ransacAvgDiff[match_pair.first][match_pair.second]);

#ifndef DP_NO_LOG
		ofstream mycoutAvg(txtName + "ransacAvg.txt", ios::app);
		mycoutAvg << match_pair.first << "--" << match_pair.second << "," << ransacAvgDiff[match_pair.first][match_pair.second] << endl;
		mycoutAvg.close();
#endif
		//计算权重
		double weightTemp = exp(-ransacAvgDiff[match_pair.first][match_pair.second] * ransacAvgDiff[match_pair.first][match_pair.second]);
		sumWeight += weightTemp;
		ransacDiffWeight[match_pair.first][match_pair.second] = weightTemp;

#ifndef DP_NO_LOG
		ofstream mycoutWeightTemp(txtName + "weightTemp.txt", ios::app);
		mycoutWeightTemp << match_pair.first << "--" << match_pair.second << "," << weightTemp << endl;
		mycoutWeightTemp.close();
#endif
	}
	//计算权重，在之前的基础上进行调整
	double avgWeight = sumWeight / pairList.size();
	for (int i = 0; i < pairList.size(); ++i)
	{
		const pair<int, int> &match_pair = pairList[i];
		ransacDiffWeight[match_pair.first][match_pair.second] = ransacDiffWeight[match_pair.first][match_pair.second] + 1 - avgWeight;
#ifndef DP_NO_LOG

		ofstream mycout(txtName + "weightFinal.txt", ios::app);
		mycout << match_pair.first << "--" << match_pair.second << "," << ransacDiffWeight[match_pair.first][match_pair.second] << endl;
		mycout.close();
#endif
	}

	return void();
}

const double MultiImages::getRansacDiffWeight(const pair<int, int> &_index_pair) const
{
	return ransacDiffWeight[_index_pair.first][_index_pair.second];
}

// Wasted
const float MultiImages::getOverlap(pair<int, int> _mask_pair) const
{
	return 0;
}

bool compareFeaturePair(const FeatureDistance &fd_1, const FeatureDistance &fd_2)
{
	return (fd_1.feature_index[0] == fd_2.feature_index[0]) ? (fd_1.feature_index[1] < fd_2.feature_index[1]) : (fd_1.feature_index[0] < fd_2.feature_index[0]);
}

vector<pair<int, int>> MultiImages::getInitialFeaturePairs(const pair<int, int> &_match_pair) const //KNN+ratio test K-邻近和比率测试，返回匹配点匹配点index索引，距离算了但是没输出，没使用
{
	const int nearest_size = 2, pair_count = 1; //等于1说明只做单向匹配
	const bool ratio_test = true, intersect = true;

	assert(nearest_size > 0);

	const int feature_size_1 = (int)images_data[_match_pair.first].getFeaturePoints().size();
	const int feature_size_2 = (int)images_data[_match_pair.second].getFeaturePoints().size();
	const int PAIR_COUNT = 2;
	const int feature_size[PAIR_COUNT] = {feature_size_1, feature_size_2};
	const int pair_match[PAIR_COUNT] = {_match_pair.first, _match_pair.second};

	vector<FeatureDistance> feature_pairs[PAIR_COUNT];
 
	for (int p = 0; p < pair_count; ++p)  //就是从A找B的特征点，还是从B找A的特征点
	{
		const int another_feature_size = feature_size[1 - p];

		const int nearest_k = min(nearest_size, another_feature_size); //这里再设置最近邻个数
		const vector<FeatureDescriptor> &feature_descriptors_1 = images_data[pair_match[p]].getFeatureDescriptors();
		const vector<FeatureDescriptor> &feature_descriptors_2 = images_data[pair_match[!p]].getFeatureDescriptors();

		for (int f1 = 0; f1 < feature_size[p]; ++f1) //遍历一个图像的每个特征点
		{
			set<FeatureDistance> feature_distance_set;  //这里是默认小到大排序，但是FeatureDistance里是大到小排序的，设置了规则
			feature_distance_set.insert(FeatureDistance(FLT_MAX, p, -1, -1)); //用于维护离f1最近的k个特征点，还带有的排序的因为是set集合
			for (int f2 = 0; f2 < feature_size[!p]; ++f2) //遍历另一张图对应的每个特征点
			{
				const double dist = FeatureDescriptor::getDistance(feature_descriptors_1[f1], feature_descriptors_2[f2], feature_distance_set.begin()->distance);
				if (dist < feature_distance_set.begin()->distance) //看似是大于号实际上是小于号，
				{
					if (feature_distance_set.size() == nearest_k)
					{
						feature_distance_set.erase(feature_distance_set.begin());
					}
					feature_distance_set.insert(FeatureDistance(dist, p, f1, f2));
				}
			}
			set<FeatureDistance>::const_iterator it = feature_distance_set.begin();
			if (ratio_test && feature_distance_set.size() >= 2)
			{
				const set<FeatureDistance>::const_iterator it2 = std::next(it, 1);
				if (nearest_k == nearest_size &&
					it2->distance * FEATURE_RATIO_TEST_THRESHOLD > it->distance)  //指的是如果最邻近和次邻近距离差距小于1.5倍
				{
					continue; //进入下一个循环的
				}
				it = it2;
			}
			feature_pairs[p].insert(feature_pairs[p].end(), it, feature_distance_set.end()); //是在结尾把从it到end的元素都插入进去
		}
	}
	vector<FeatureDistance> feature_pairs_result;
	if (pair_count == PAIR_COUNT)
	{
		sort(feature_pairs[0].begin(), feature_pairs[0].end(), compareFeaturePair);
		sort(feature_pairs[1].begin(), feature_pairs[1].end(), compareFeaturePair);
		if (intersect)
		{
			set_intersection(feature_pairs[0].begin(), feature_pairs[0].end(),
							 feature_pairs[1].begin(), feature_pairs[1].end(),
							 std::inserter(feature_pairs_result, feature_pairs_result.begin()),
							 compareFeaturePair);
		}
		else
		{
			set_union(feature_pairs[0].begin(), feature_pairs[0].end(),
					  feature_pairs[1].begin(), feature_pairs[1].end(),
					  std::inserter(feature_pairs_result, feature_pairs_result.begin()),
					  compareFeaturePair);
		}
	}
	else
	{
		feature_pairs_result = std::move(feature_pairs[0]); //就是把feature_pairs[0]的内容移动到feature_pairs_result中
	}

	vector<double> distances;
	distances.reserve(feature_pairs_result.size());
	for (int i = 0; i < feature_pairs_result.size(); ++i)
	{
		distances.emplace_back(feature_pairs_result[i].distance);
	}
	double mean, std;
	Statistics::getMeanAndSTD(distances, mean, std); //计算均值和标准差

	const double OUTLIER_THRESHOLD = (INLIER_TOLERANT_STD_DISTANCE * std) + mean;  //计算离群点阈值
	vector<pair<int, int>> initial_indices;
	initial_indices.reserve(feature_pairs_result.size());
	for (int i = 0; i < feature_pairs_result.size(); ++i)
	{
		if (feature_pairs_result[i].distance < OUTLIER_THRESHOLD)
		{
			initial_indices.emplace_back(feature_pairs_result[i].feature_index[0],
										 feature_pairs_result[i].feature_index[1]);
		}
	}
	return initial_indices;
}

Mat MultiImages::textureMapping(const vector<vector<Point2>> &_vertices,
								const Size2 &_target_size,
								const BLENDING_METHODS &_blend_method) const
/*
用前一步优化得到的顶点坐标 _vertices，
把每张原始图像按 mesh 三角形进行仿射 warp，
得到对齐后的 warped images，
最后再按指定的 blending 方法把它们融合成一张最终图像。*/
{
	vector<Mat> warp_images;
	return textureMapping(_vertices, _target_size, _blend_method, warp_images);
}

Mat MultiImages::textureMapping(const vector<vector<Point2>> &_vertices,  //
								const Size2 &_target_size,
								const BLENDING_METHODS &_blend_method,  //平均融合or线性融合
								vector<Mat> &_warp_images) const
 // images_data 

{

	cv::TickMeter tm;
	tm.start();
	
	vector<Mat> weight_mask, new_weight_mask;
	vector<Point2> origins;
	vector<Rect_<FLOAT_TYPE>> rects = getVerticesRects<FLOAT_TYPE>(_vertices);  //获取xy方向的最小最大值，构造最小外接矩形返回（也就是最大值减去最小值得到矩阵大小）

	switch (_blend_method)
	{
	case BLEND_AVERAGE:
		break; //防止执行下面的case
	case BLEND_LINEAR:
		weight_mask = getMatsLinearBlendWeight(getImages());  //返回权重矩阵的，就是中间权重高周围低  ，，getImages()返回的是原始图像内容是Mat
		break;
	default:
		printError("F(textureMapping) BLENDING METHOD");
		;
	}
#ifdef DP_NO_LOG
	if(have_read_mesh==0){
		for (int i = 0; i < rects.size(); ++i)
		{
			cout << images_data[i].file_name << " rect = " << rects[i] << endl;
		}
	}
#endif
	_warp_images.reserve(_vertices.size());
	origins.reserve(_vertices.size());
	new_weight_mask.reserve(_vertices.size());

	const int NO_GRID = -1, TRIANGLE_COUNT = 3, PRECISION = 0;
	const int SCALE = pow(2, PRECISION);


	for (int i = 0; i < images_data.size(); ++i)
	{
		const vector<Point2> &src_vertices = images_data[i].mesh_2d->getVertices();
		const vector<Indices> &polygons_indices = images_data[i].mesh_2d->getPolygonsIndices(); //每个网格的四个顶点
		const Point2 origin(rects[i].x, rects[i].y); //最小值x，最小值y  相当于源点

		const Point2 shift(0.5, 0.5);

		vector<Mat> affine_transforms;   //仿射变换
		affine_transforms.reserve(polygons_indices.size() * (images_data[i].mesh_2d->getTriangulationIndices().size()));  // 012  023
		int mask_width = rects[i].width + shift.x;
		int mask_height = rects[i].height + shift.y;

		// 确保尺寸不为负数
		mask_width = max(mask_width, 0);
		mask_height = max(mask_height, 0);
		Mat polygon_index_mask(mask_height, mask_width, CV_32SC1, Scalar::all(NO_GRID));  //画布大小，填充的不是颜色而是ID  CV_32SC1 32SC1表示每个像素点是一个32位的整数  初始值都是-1 单通道
		int label = 0;
		for (int j = 0; j < polygons_indices.size(); ++j)//对每个网格做
		{
			//[ [0,1,2],[0,2,3] ]
			for (int k = 0; k < images_data[i].mesh_2d->getTriangulationIndices().size(); ++k) //每个三角剖分
			{
				//[0,1,2]
				const Indices &index = images_data[i].mesh_2d->getTriangulationIndices()[k];
				const Point2i contour[] = {
					(_vertices[i][polygons_indices[j].indices[index.indices[0]]] - origin) * SCALE,
					(_vertices[i][polygons_indices[j].indices[index.indices[1]]] - origin) * SCALE,
					(_vertices[i][polygons_indices[j].indices[index.indices[2]]] - origin) * SCALE,
				};
				fillConvexPoly(polygon_index_mask, contour, TRIANGLE_COUNT, label, LINE_AA, PRECISION);  //把一个凸多边形（通常是三角形）填充到一张 mask 图像中，用 label 作为填充值。就是说啊将三角形填充到mask图像中，填充值是label，这个label可以用作索引

				Point2f src[] = {
					_vertices[i][polygons_indices[j].indices[index.indices[0]]] - origin,
					_vertices[i][polygons_indices[j].indices[index.indices[1]]] - origin,
					_vertices[i][polygons_indices[j].indices[index.indices[2]]] - origin};
				Point2f dst[] = {
					src_vertices[polygons_indices[j].indices[index.indices[0]]],
					src_vertices[polygons_indices[j].indices[index.indices[1]]],
					src_vertices[polygons_indices[j].indices[index.indices[2]]]};
				affine_transforms.emplace_back(getAffineTransform(src, dst));  //获取仿射变换矩阵  dst=A⋅src
				++label;
			}
		}
		
	


		//对透明度 色彩 权重矩阵进行像素级遍历处理
		Mat image = Mat::zeros(mask_height, mask_width, CV_8UC4);  
		Mat w_mask = (_blend_method != BLEND_AVERAGE) ? Mat::zeros(image.size(), CV_32FC1) : Mat();
		Mat map_x(image.size(), CV_32FC1, Scalar(-1));
		Mat map_y(image.size(), CV_32FC1, Scalar(-1));

		tbb::parallel_for(// 将变化后的图像的像素点和原始图像的像素点建立映射关系
			tbb::blocked_range<int>(0, image.rows),
			[&](const tbb::blocked_range<int>& r)
		{
			for (int y = r.begin(); y < r.end(); ++y)
			{
				for (int x = 0; x < image.cols; ++x)
				{
					int polygon_index = polygon_index_mask.at<int>(y, x);
					if (polygon_index == NO_GRID)
						continue;

					Point2 p_f = applyTransform2x3<FLOAT_TYPE>(
						x, y, affine_transforms[polygon_index]);

					if (p_f.x < 0 || p_f.y < 0 ||
						p_f.x >= images_data[i].img.cols ||
						p_f.y >= images_data[i].img.rows)
						continue;

							// 只记录映射关系，不做采样！
					map_x.at<float>(y, x) = p_f.x;
					map_y.at<float>(y, x) = p_f.y;
				}
			}
		});
		Mat image_bgr;
		cv::remap(
			images_data[i].img,
			image_bgr,
			map_x,
			map_y,
			cv::INTER_LINEAR,
			cv::BORDER_TRANSPARENT
		);
		Mat alpha;
		cv::remap(
			images_data[i].alpha_mask,
			alpha,
			map_x,
			map_y,
			cv::INTER_LINEAR,
			cv::BORDER_CONSTANT,
			Scalar(0)
		);

		if (_blend_method != BLEND_AVERAGE)
		{
			cv::remap(
				weight_mask[i],
				w_mask,
				map_x,
				map_y,
				cv::INTER_LINEAR,
				cv::BORDER_CONSTANT,
				Scalar(0)
			);
		}

		tbb::parallel_for(
			tbb::blocked_range<int>(0, image.rows),
			[&](const tbb::blocked_range<int>& r)
		{
			for (int y = r.begin(); y < r.end(); ++y)
			{
				const Vec3b* bgr_ptr = image_bgr.ptr<Vec3b>(y);
				const uchar*  a_ptr  = alpha.ptr<uchar>(y);
				Vec4b* out_ptr       = image.ptr<Vec4b>(y);

				for (int x = 0; x < image.cols; ++x)
				{
					const Vec3b& c = bgr_ptr[x];
					out_ptr[x] = Vec4b(c[0], c[1], c[2], a_ptr[x]);
				}
			}
		});

		_warp_images.emplace_back(image);  //变换后的图像
		origins.emplace_back(rects[i].x, rects[i].y); //
		if (_blend_method != BLEND_AVERAGE)
		{
			new_weight_mask.emplace_back(w_mask);  //插值后的权重矩阵
		}

		if (image.empty())
		{
			continue;
		}

		// switch (RUN_TYPE)
		// {
		// case TYPE::GES_GSP:
		// 	imwrite(parameter.debug_dir + parameter.file_name + images_data[i].file_name + "_[Ours]_item_wraping.png", image);
		// 	break;

		// case TYPE::GSP:
		// 	imwrite(parameter.debug_dir + parameter.file_name + images_data[i].file_name + "_[GSP]_item_wraping.png", image);
		// 	break;
		// default:
		// 	break;
		// }
	}
	tm.stop();
	cout<<"textureMapper for  consumption of time :"<< tm.getTimeMilli()<<endl;
	//之前是将每张图变换然后投射到画布上，下面是将这些变换后的图像融合成一张最终图像
	return Blending(_warp_images, origins, _target_size, new_weight_mask, _blend_method == BLEND_AVERAGE);  //测下来都是小于1毫秒的
}

void MultiImages::writeResultWithMesh(const Mat &_result,
									  const vector<vector<Point2>> &_vertices,
									  const string &_postfix,
									  const bool _only_border) const
{
#ifndef DP_NO_LOG
	const int line_thickness = 2;
	const Mat result(_result.size() + Size(line_thickness * 6, line_thickness * 6), CV_8UC4);
	const Point2 shift(line_thickness * 3, line_thickness * 3);
	const Rect rect(shift, _result.size());
	if (rect.width <= 0 || rect.height <= 0)
	{
		return; // 如果结果图像无效，直接退出，无需任何操作
	}

	switch (_result.channels())
	{
	case 3:
	{
		// 如果 _result 是3通道，把它转换成4通道再复制
		Mat result_4c;
		cvtColor(_result, result_4c, COLOR_BGR2BGRA);
		result_4c.copyTo(result(rect));
	};
	break;
	case 4:
	{
		// 如果已经是4通道，直接复制
		_result.copyTo(result(rect));
	}
	break;
	default:
	{
		// 其他情况（如单通道），转换为3通道再转4通道
		Mat result_3c, result_4c;
		if (_result.channels() == 1)
		{
			cvtColor(_result, result_3c, COLOR_GRAY2BGR);
		}
		else
		{
			result_3c = _result; // 假设是其他可被解释为3通道的格式
		}
		cvtColor(result_3c, result_4c, COLOR_BGR2BGRA);
		result_4c.copyTo(result(rect));
	}
	}

	for (int i = 0; i < images_data.size(); ++i)
	{
		Mat item_img(_result.size() + Size(line_thickness * 6, line_thickness * 6), CV_8UC4);
		string mesh_img_name = "-Mesh";
		const Scalar &color = getBlueToRedScalar((2. * i / (images_data.size() - 1)) - 1) * 255;
		const vector<Edge> &edges = images_data[i].mesh_2d->getEdges();
		vector<int> edge_indices;
		if (_only_border)
		{
			edge_indices = images_data[i].mesh_2d->getBoundaryEdgeIndices();
			mesh_img_name = "-Border";
		}
		else
		{
			mesh_img_name = "-Mesh";
			edge_indices.reserve(edges.size());
			for (int j = 0; j < edges.size(); ++j)
			{
				edge_indices.emplace_back(j);
			}
		}
		for (int j = 0; j < edge_indices.size(); ++j)
		{
			line(result,
				 _vertices[i][edges[edge_indices[j]].indices[0]] + shift,
				 _vertices[i][edges[edge_indices[j]].indices[1]] + shift, color, line_thickness, LINE_8);

			line(item_img, _vertices[i][edges[edge_indices[j]].indices[0]] + shift,
				 _vertices[i][edges[edge_indices[j]].indices[1]] + shift, color, line_thickness, LINE_8);
		}

		imwrite(parameter.debug_dir + parameter.file_name + images_data[i].file_name + _postfix + mesh_img_name + ".png", item_img);
	}

	imwrite(parameter.debug_dir + parameter.file_name + _postfix + ".png", result(rect));
#endif
}

const vector<vector<vector<Point2>>> &MultiImages::getTwoImgFeatureMatches(pair<int, int> _mask_pair_) const
{

	vector<pair<int, int>> feature_pair_ = getTwoImgFeaturePairs(_mask_pair_);
	const int &m1 = _mask_pair_.first, &m2 = _mask_pair_.second;

	feature_matches[m1][m2].reserve(feature_pair_.size());
	feature_matches[m2][m1].reserve(feature_pair_.size());
	const vector<Point2> &m1_fpts = images_data[m1].getFeaturePoints();
	const vector<Point2> &m2_fpts = images_data[m2].getFeaturePoints();
	for (int j = 0; j < feature_pair_.size(); ++j)
	{
		feature_matches[m1][m2].emplace_back(m1_fpts[feature_pair_[j].first]);
		feature_matches[m2][m1].emplace_back(m2_fpts[feature_pair_[j].second]);
	}
	return feature_matches;
}

vector<pair<int, int>> MultiImages::getTwoImgFeaturePairs(pair<int, int> _mask_pair_) const
{

	const vector<pair<int, int>> &initial_indices = getInitialFeaturePairs(_mask_pair_);
	const vector<Point2> &m1_fpts = images_data[_mask_pair_.first].getFeaturePoints();
	const vector<Point2> &m2_fpts = images_data[_mask_pair_.second].getFeaturePoints();
	vector<Point2> X, Y;
	X.reserve(initial_indices.size());
	Y.reserve(initial_indices.size());
	int flag = 0;
	for (int j = 0; j < initial_indices.size(); ++j)
	{
		const pair<int, int> it = initial_indices[j];
		if (it.first < 0 || it.second == -1)
		{
			flag = 1;
			continue;
		}
		X.emplace_back(m1_fpts[it.first]);
		Y.emplace_back(m2_fpts[it.second]);
	}
	vector<pair<int, int>> result;
	if (X.size() < HOMOGRAPHY_MODEL_MIN_POINTS || Y.size() < HOMOGRAPHY_MODEL_MIN_POINTS)
	{
		cout << "[INFO] Not enough valid points (" << X.size() << ", " << Y.size() << ") for image pair ("
			 << _mask_pair_.first << ", " << _mask_pair_.second << ") after filtering. Skipping RANSAC." << endl;
		return result;
	}
	result = getFeaturePairsBySequentialRANSAC(_mask_pair_, X, Y, initial_indices);

	return result;
}

double MultiImages::getRMSE(vector<vector<Point2>> _vertices) const
{
	string file_name = RUN_TYPE ? "[DPS]" : "[GPS]";
	ofstream _f(parameter.debug_dir + parameter.file_name + "-RMSE-" +
					file_name +
					".txt",
				ios::out);

	const vector<pair<int, int>> &images_match_graph_pair_list = parameter.getImagesMatchGraphPairList();

	for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
	{
		const pair<int, int> &match_pair = images_match_graph_pair_list[i];
		const int &m1 = match_pair.first, &m2 = match_pair.second;
		if (feature_matches[m1][m2].size() == 0)
		{
			getTwoImgFeatureMatches(pair<int, int>(m1, m2));
		}
	}

	vector<Rect_<FLOAT_TYPE>> rects = getVerticesRects<FLOAT_TYPE>(_vertices);
	int feature_num = 0;
	double rmse_temp = 0.0;

	for (int i = 0; i < images_match_graph_pair_list.size(); ++i)
	{
		const pair<int, int> &match_pair = images_match_graph_pair_list[i];
		const int &m1 = match_pair.first, &m2 = match_pair.second;

		feature_num += feature_matches[m1][m2].size();
		double temp__ = rmse_temp;
		const vector<Indices> &m1_polygons_indice = images_data[m1].mesh_2d->getPolygonsIndices(); // 得到网格四个顶点索引
		const vector<Point2> &m1_vertices = images_data[m1].mesh_2d->getVertices();
		for (int j = 0; j < feature_matches[m1][m2].size(); ++j)
		{
			// get mesh indices and vertex coordinates
			int m1_j_indice = images_data[m1].mesh_2d->getGridIndexOfPoint(feature_matches[m1][m2][j]);
			int m2_j_indice = images_data[m2].mesh_2d->getGridIndexOfPoint(feature_matches[m2][m1][j]);
			if ((m1_j_indice > images_data[m1].mesh_2d->nh * images_data[m1].mesh_2d->nw) || (m1_j_indice < 0) ||
				(m2_j_indice > images_data[m1].mesh_2d->nh * images_data[m1].mesh_2d->nw) || (m2_j_indice < 0))
			{
				feature_num -= feature_matches[m1][m2].size();
				rmse_temp = temp__;
				break;
			}
			int m1Tom2_p1_temp = VerifyVertices(feature_matches[m1][m2][j], m1_j_indice, m1_polygons_indice, m1_vertices);
			int m1Tom2_p2_temp = VerifyVertices(feature_matches[m2][m1][j], m2_j_indice, m1_polygons_indice, m1_vertices);

			Mat m1Tom2_p1_affineTransform = _getAffineTransform(_vertices, m1, m1_polygons_indice, m1_j_indice, m1Tom2_p1_temp, m1_vertices);
			Mat m1Tom2_p2_affineTransform = _getAffineTransform(_vertices, m2, m1_polygons_indice, m2_j_indice, m1Tom2_p2_temp, m1_vertices);

			Point2 m1Tom2_p1_f = applyTransform2x3<FLOAT_TYPE>(feature_matches[m1][m2][j].x, feature_matches[m1][m2][j].y, m1Tom2_p1_affineTransform);
			Point2 m1Tom2_p2_f = applyTransform2x3<FLOAT_TYPE>(feature_matches[m2][m1][j].x, feature_matches[m2][m1][j].y, m1Tom2_p2_affineTransform);

			rmse_temp += sqrt(Point2dDis(m1Tom2_p1_f, m1Tom2_p2_f));
		}
	}
	double res = sqrt(rmse_temp / feature_num);
	_f << "RMSE: " << res << endl;
	_f.close();
	return res;
}

pair<double, double> MultiImages::getWarpingResidual(vector<vector<Point2>> _vertices) const
{
	string file_name = RUN_TYPE ? "[DPS]" : "[GPS]";
	ofstream _f(parameter.debug_dir + parameter.file_name + "-W_Residual-" +
					file_name +
					".txt",
				ios::out);

	double residual_avg = 0, residual_sd = 0;
	for (int i = 0; i < images_data.size(); ++i)
	{

		const vector<Edge> &edges = images_data[i].mesh_2d->getEdges();

		int nw = images_data[i].mesh_2d->nw;
		int nh = images_data[i].mesh_2d->nh;
		vector<vector<Point2f>> rows, cols;
		rows.resize(nh + 1);
		cols.resize(nw + 1);

		int row_index = 0;
		for (int row_index = 0; row_index <= nh; row_index++)
		{
			int j = row_index * (nw * 2 + 1);
			int stride = 2;
			if (row_index == nh)
			{
				stride = 1;
			}

			vector<Point2f> row_item;
			row_item.reserve(nw + 1);
			for (int x = 0; j < edges.size() && x <= nw - 1; j = j + stride, x++)
			{
				Point2f e_start_p = _vertices[i][edges[j].indices[0]];
				Point2f e_end_p = _vertices[i][edges[j].indices[1]];
				row_item.emplace_back(e_start_p);
				if (x == nw - 1)
				{
					row_item.emplace_back(e_end_p);
				}
			}
			rows[row_index] = row_item;
		}

		int col_index = 0;
		for (int col_index = 0; col_index <= nw; col_index++)
		{
			int j = col_index * 2 + 1;
			if (col_index == nw)
			{
				j--;
			}

			vector<Point2f> col_item;
			col_item.reserve(nh + 1);
			for (int y = 0; j < edges.size() && y <= nh - 1; j = j + nw * 2 + 1, y++)
			{
				Point2f e_start_p = _vertices[i][edges[j].indices[0]];
				Point2f e_end_p = _vertices[i][edges[j].indices[1]];
				col_item.emplace_back(e_start_p);
				if (y == nh - 1)
				{
					col_item.emplace_back(e_end_p);
				}
			}
			cols[col_index] = col_item;
		}

		double sum_avg = 0, sum_standard_deviation = 0;
		for (int j_row = 0; j_row < rows.size(); j_row++)
		{
			vector<Point2f> row_item = rows[j_row];
			Vec4f line_para;
			fitLine(row_item, line_para, DIST_L2, 0, 1e-2, 1e-2);
			pair<double, double> data = getLineResidual(row_item, line_para);
			sum_avg += data.first;
			sum_standard_deviation += data.second;
		}
		for (int j_col = 0; j_col < cols.size(); j_col++)
		{
			vector<Point2f> col_item = cols[j_col];
			Vec4f line_para;
			fitLine(col_item, line_para, DIST_L2, 0, 1e-2, 1e-2);
			pair<double, double> data = getLineResidual(col_item, line_para);
			sum_avg += data.first;
			sum_standard_deviation += data.second;
		}
		residual_avg += sum_avg / (rows.size() + cols.size());
		residual_sd += sum_standard_deviation / (rows.size() + cols.size());

		_f << "Image index: " << i << " avg: " << residual_avg << " sd: " << residual_sd << endl;
	}
	residual_avg = residual_avg / images_data.size();
	residual_sd = residual_sd / images_data.size();
	_f << "" << residual_avg << "       " << residual_sd << endl;
	_f.close();
	return pair<double, double>(residual_avg, residual_sd);
}

void MultiImages::writeImageOfFeaturePairs(const string &_name,
										   const pair<int, int> &_match_pair,
										   const vector<pair<int, int>> &_pairs) const
{
#ifndef DP_NO_LOG
	cout << images_data[_match_pair.first].file_name << "-" << images_data[_match_pair.second].file_name << " " << _name << " feature pairs = " << _pairs.size() << endl;

	const vector<Point2> &m1_fpts = images_data[_match_pair.first].getFeaturePoints();
	const vector<Point2> &m2_fpts = images_data[_match_pair.second].getFeaturePoints();
	vector<Point2> f1, f2;
	f1.reserve(_pairs.size());
	f2.reserve(_pairs.size());
	for (int i = 0; i < _pairs.size(); ++i)
	{
		f1.emplace_back(m1_fpts[_pairs[i].first]);
		f2.emplace_back(m2_fpts[_pairs[i].second]);
	}
	Mat image_of_feauture_pairs = getImageOfFeaturePairs(images_data[_match_pair.first].img,
														 images_data[_match_pair.second].img,
														 f1, f2);
	imwrite(parameter.debug_dir +
				"feature_pairs-" + _name + "-" +
				images_data[_match_pair.first].file_name + "-" +
				images_data[_match_pair.second].file_name + "-" +
				to_string(_pairs.size()) +
				images_data[_match_pair.first].file_extension,
			image_of_feauture_pairs);
#endif
}

int timeransac = 0;
void MultiImages::drawRansac(const int img_index, const int img_index_second,
							 const vector<pair<int, int>> &_initial_indices, const vector<char> &_mask) const
{
#ifndef DP_NO_LOG
	Mat img1 = images_data[img_index].img;
	Mat img2 = images_data[img_index_second].img;
	const int CIRCLE_RADIUS = 5;
	const int CIRCLE_THICKNESS = 1;
	const int LINE_THICKNESS = 1;
	const int RGB_8U_RANGE = 256;

	Mat result = Mat::zeros(max(img1.rows, img2.rows), img1.cols + img2.cols, CV_8UC3);
	Mat left(result, Rect(0, 0, img1.cols, img1.rows));
	Mat right(result, Rect(img1.cols, 0, img2.cols, img2.rows));

	Mat img1_8UC3, img2_8UC3;

	if (img1.type() == CV_8UC3)
	{
		img1_8UC3 = img1;
		img2_8UC3 = img2;
	}
	else
	{
		img1.convertTo(img1_8UC3, CV_8UC3);
		img2.convertTo(img2_8UC3, CV_8UC3);
	}
	img1_8UC3.copyTo(left);
	img2_8UC3.copyTo(right);

	const vector<Point2> &m1_fpts = images_data[img_index].getFeaturePoints();
	const vector<Point2> &m2_fpts = images_data[img_index_second].getFeaturePoints();
	vector<Point2> f1, f2;
	f1.reserve(_initial_indices.size());
	f2.reserve(_initial_indices.size());
	for (int i = 0; i < _initial_indices.size(); ++i)
	{
		f1.emplace_back(m1_fpts[_initial_indices[i].first]);
		f2.emplace_back(m2_fpts[_initial_indices[i].second]);
	}

	for (int i = 0; i < f1.size(); ++i)
	{

		Scalar colorLine(255, 255, 255);
		Scalar colorOut(0, 0, 0);
		Scalar colorIn(255, 0, 0);

		if (_mask[i] == 1)
		{
			circle(result, f1[i], CIRCLE_RADIUS, colorIn, CIRCLE_THICKNESS, LINE_AA);
			line(result, f1[i], f2[i] + Point2(img1.cols, 0), colorLine, LINE_THICKNESS, LINE_AA);
			circle(result, f2[i] + Point2(img1.cols, 0), CIRCLE_RADIUS, colorIn, CIRCLE_THICKNESS, LINE_AA);
		}
		else
		{
			circle(result, f1[i], CIRCLE_RADIUS, colorOut, CIRCLE_THICKNESS, LINE_AA);
			circle(result, f2[i] + Point2(img1.cols, 0), CIRCLE_RADIUS, colorOut, CIRCLE_THICKNESS, LINE_AA);
		}
	}

	imwrite(parameter.debug_dir +
				"ransac-" + to_string(timeransac) +
				images_data[img_index].file_extension,
			result);
	timeransac++;
#endif
}

const vector<vector<vector<InterpolateVertex>>> &MultiImages::getSamplesInterpolation() const
{
	if (content_mesh_interpolation.empty()) //多张图只需要算一次，所以缓存一下
	{
		content_mesh_interpolation.resize(images_data.size());
		const vector<vector<vector<Point>>> &content_sample_points = getContentSamplePoints();
		for (int i = 0; i < content_sample_points.size(); ++i)  //遍历每条边（包含头尾和采样点）
		{
			content_mesh_interpolation[i].resize(content_sample_points[i].size());
			for (int j = 0; j < content_sample_points[i].size(); ++j)
			{
				content_mesh_interpolation[i][j].reserve(content_sample_points[i][j].size());
				for (int k = 0; k < content_sample_points[i][j].size(); ++k)
					content_mesh_interpolation[i][j].emplace_back(images_data[i].mesh_2d->getInterpolateVertex(content_sample_points[i][j][k]));
			}
		}
	}
	return content_mesh_interpolation;
}

const vector<vector<vector<pair<double, double>>>> &MultiImages::getTermUV() const
{
	if (content_term_uv.empty())
	{
		content_term_uv.reserve(images_data.size());
		const vector<vector<vector<Point>>> &content_sample_points = getContentSamplePoints();
		for (int i = 0; i < content_sample_points.size(); ++i)
		{
			content_term_uv.push_back(calcTriangleUV(content_sample_points[i]));
		}
	}
	return content_term_uv;
}

const vector<vector<vector<Point>>> &MultiImages::getContentSamplePoints() const //返回的是每张图每条线线头尾和线的采样点，weight是带权重的线和采样点
{
	if (content_sample_points.empty()) //说明这个函数只会在第一次调用时真正执行一次，之后直接返回缓存的结果。
	{
		content_sample_points.resize(images_data.size());
		for (int i = 0; i < images_data.size(); i++)
		{
			//	if(images_data[i].getContentSamplesPoint().empty())
			//	content_sample_points.push_back(vector<vector<Point>>(1,vector<Point>(1,Point(65535,65535))));
			//	else
			vector<double> weight;
			content_sample_points[i] = images_data[i].getContentSamplesPoint(weight); //返回的是线头尾和线的采样点，weight是带权重的线和采样点
			content_line_weights.emplace_back(weight);
		}
	}
	return content_sample_points;
}

const vector<vector<pair<double, double>>> MultiImages::calcTriangleUV(const vector<vector<Point>> samples) const
{
	vector<vector<pair<double, double>>> uvs;
	uvs.reserve(samples.size());
	if (samples.size() <= 0)
	{
		return uvs;
	}

	for (int i = 0; i < samples.size(); i++)
	{
		vector<pair<double, double>> item_uvs;

		vector<Point> item = samples[i];
		Point2 start = item[0], end = item[1];
		item_uvs.reserve(item.size() - 2);

		for (int j = 2; j < item.size(); j++)
		{
			Point2 sample(item[j].x, item[j].y);
			Vector3d ab = trans2Vector(end - start), ac = trans2Vector(sample - start);
			double abNormal = ab.norm(), acNormal = ac.norm();

			double s = ac.cross(ab).norm() / 2;
			double h = s * 2 / abNormal;
			double stroke = sqrt(ac.norm() * ac.norm() - h * h);

			double v = h / ab.norm();
			double u = stroke / ab.norm();

			if (0 <= ab.dot(ac) / (ab.norm() * ac.norm()))
			{
				u = u;
			}
			else
			{
				u = -u;
			}

			if (ab.cross(ac)(2) <= 0)
			{
				v = v;
			}
			else
			{
				v = -v;
			}

			item_uvs.emplace_back(u, v);
		}
		uvs.push_back(item_uvs);
	}

	return uvs;
}

const vector<vector<vector<double>>> &MultiImages::getSamplesWeight() const
{
	if (samplesWeight.empty())
	{
		double throsholdMin = 0.02;
		const vector<vector<vector<InterpolateVertex>>> &content_interpolation = getSamplesInterpolation();
		samplesWeight.resize(content_interpolation.size());

		vector<vector<double>> images_polygon_distance_to_nonOverlap;
		images_polygon_distance_to_nonOverlap.resize(images_data.size());

		const vector<vector<bool>> &images_features_mask = getImagesFeaturesMaskByMatchingPoints();

		const vector<vector<InterpolateVertex>> &mesh_interpolate_vertex_of_matching_pts = getInterpolateVerticesOfMatchingPoints();

		for (int i = 0; i < images_polygon_distance_to_nonOverlap.size(); ++i)
		{ // 图像个数,遍历每个图像
			vector<vector<InterpolateVertex>> oneImageSamples = content_interpolation[i];
			samplesWeight[i].resize(oneImageSamples.size());

			const int polygons_count = (int)images_data[i].mesh_2d->getPolygonsIndices().size();

			vector<bool> polygons_has_matching_pts(polygons_count, false);

			for (int j = 0; j < images_features_mask[i].size(); ++j)
			{
				if (!images_features_mask[i][j])
				{
					polygons_has_matching_pts[mesh_interpolate_vertex_of_matching_pts[i][j].polygon] = true;
				}
			}
			images_polygon_distance_to_nonOverlap[i].reserve(polygons_count);

			priority_queue<dijkstraNode> que;
			for (int j = 0; j < polygons_has_matching_pts.size(); ++j)
			{
				if (polygons_has_matching_pts[j])
				{
					polygons_has_matching_pts[j] = false;
					images_polygon_distance_to_nonOverlap[i].emplace_back(0);
					que.push(dijkstraNode(j, j, 0));
				}
				else
				{
					images_polygon_distance_to_nonOverlap[i].emplace_back(FLT_MAX);
				}
			}

			const vector<Indices> &polygons_neighbors = images_data[i].mesh_2d->getPolygonsNeighbors();
			const vector<Point2> &polygons_center = images_data[i].mesh_2d->getPolygonsCenter();
			while (que.empty() == false)
			{
				const dijkstraNode now = que.top();
				const int index = now.pos;
				que.pop();
				if (polygons_has_matching_pts[index] == false)
				{
					polygons_has_matching_pts[index] = true;
					for (int j = 0; j < polygons_neighbors[index].indices.size(); ++j)
					{
						const int n = polygons_neighbors[index].indices[j];
						if (polygons_has_matching_pts[n] == false)
						{
							const double dis = norm(polygons_center[n] - polygons_center[now.from]);
							if (images_polygon_distance_to_nonOverlap[i][n] > dis)
							{
								images_polygon_distance_to_nonOverlap[i][n] = dis;
								que.push(dijkstraNode(now.from, n, dis));
							}
						}
					}
				}
			}
			for (int j = 0; j < oneImageSamples.size(); j++)
			{
				samplesWeight[i][j].resize(oneImageSamples[j].size(), 1.0);
				double maxWeight = -1;
				for (int k = 0; k < oneImageSamples[j].size(); k++)
				{
					InterpolateVertex item = oneImageSamples[j][k];
					double distanceToNonOverlop = images_polygon_distance_to_nonOverlap[i][item.polygon];
					if (distanceToNonOverlop == 0)
					{
						samplesWeight[i][j][k] = 1;
						maxWeight = 1;
						continue;
					}
					Point2 p = polygons_center[item.polygon];
					double distanceToImageBorder = min(p.x, p.y);
					double ratio = distanceToNonOverlop / (distanceToImageBorder + distanceToNonOverlop);
					double sampleWeight = 0.5 * (cos(ratio * M_PI) + 1);
					sampleWeight = max(sampleWeight, throsholdMin);
					if (sampleWeight > maxWeight)
					{
						maxWeight = sampleWeight;
					}
					samplesWeight[i][j][k] = sampleWeight;
				}
			}
		}
	}

	return samplesWeight;
}
double Point2dDis(Point2d p1, Point2d p2)
{
	return (pow((p1.x - p2.x), 2) + pow((p1.y - p2.y), 2));
}

int VerifyVertices(Point2d p1, int m1Tom2_p1_index, const vector<Indices> &m1_polygons_indice, const vector<Point2> &m1_vertices)
{
	int m1_temp;
	if (Point2dDis(p1, m1_vertices[m1_polygons_indice[m1Tom2_p1_index].indices[1]]) >
		Point2dDis(p1, m1_vertices[m1_polygons_indice[m1Tom2_p1_index].indices[3]]))
		m1_temp = m1_polygons_indice[m1Tom2_p1_index].indices[3];
	else
		m1_temp = m1_polygons_indice[m1Tom2_p1_index].indices[1];
	return m1_temp;
}

Mat _getAffineTransform(vector<vector<Point2>> &_vertices, int m1, const vector<Indices> &m1_polygons_indice, int m1Tom2_p1_index, int m1Tom2_p1_temp, const vector<Point2> &m1_vertices)
{
	Point2f src[] = {
		m1_vertices[m1_polygons_indice[m1Tom2_p1_index].indices[0]],
		m1_vertices[m1_polygons_indice[m1Tom2_p1_index].indices[2]],
		m1_vertices[m1Tom2_p1_temp]};

	Point2f dst[] = {
		_vertices[m1][m1_polygons_indice[m1Tom2_p1_index].indices[0]],
		_vertices[m1][m1_polygons_indice[m1Tom2_p1_index].indices[2]],
		_vertices[m1][m1Tom2_p1_temp]};
	Mat affineTransform = getAffineTransform(src, dst);
	return affineTransform;
}

pair<double, double> getLineResidual(vector<Point2f> _vertices, Vec4f _line_param)
{
	double a, b, c; // ax+by+c = 0;
	if (_line_param[0] == 0)
	{
		b = 0;
		a = 1;
		c = -(_line_param[2]);
	}
	else
	{
		a = _line_param[1] / _line_param[0];
		c = _line_param[3] - a * (_line_param[2]);
		b = -1;
	}
	double sum = 0;
	double item_residual = 0;
	vector<double> residuals;
	residuals.reserve(_vertices.size());
	Point2f p_item;
	for (int i = 0; i < _vertices.size(); i++)
	{
		p_item = _vertices[i];
		item_residual = abs(a * p_item.x + b * p_item.y + c) / sqrt(a * a + b * b);
		sum += pow(item_residual, 2);
		residuals.emplace_back(item_residual);
	}
	double avg = sqrt(sum / _vertices.size());
	double s = 0;
	for (int i = 0; i < residuals.size(); i++)
	{
		s += pow(residuals[i] - avg, 2) / residuals.size();
	}
	s = sqrt(s);
	return pair<double, double>(avg, s);
}
