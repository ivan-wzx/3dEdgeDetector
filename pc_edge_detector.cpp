#include <eigen3/Eigen/Dense>

#include <pcl/ModelCoefficients.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

#include <iostream>
#include <fstream>
#include <vector>
#include <algorithm>

#include <stdlib.h>
#include <math.h>

#define PI 3.1415926

using namespace std;
using namespace Eigen;

struct mVec3{
	float x, y, z;
};

struct mVec4{
	float x,y,z;
	float theta;
};

bool compareAngle(const mVec4 &v0, const mVec4 &v1) {
	return v0.theta < v1.theta; 
}

bool compareZ(const mVec4 &v0, const mVec4 &v1) {
	return v0.z < v1.z;
}

int main(int argc, char** argv) {

	if (argc!=6) {
		cout << "Usage: EdgeDetector input.txt output0.txt output1.txt window_size(z) window_size(theta)" << endl;
		return -1;
	}
	char *inputfile = argv[1];
	char *outputfile = argv[2];
	char *outputfile1 = argv[3];
	int w_z = atoi(argv[4]);
	float w_theta = atof(argv[5]);

	ifstream input(inputfile);
	if (!input.is_open()) {
		std::cout << "Open file error!" << std::endl;
		return -1;
	}

	vector<vector<mVec3> > pc;
	vector<mVec4> pc_organized;
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
	
	float x,y,z;
	float tmp;
	int label, id, lastId = 0;
	vector<mVec3> *pcframe = new vector<mVec3>;
	while (!input.eof()) {
		input >> x >> y >> z;
		input >> tmp;
		input >> id >> label;
		
		if (x > 0) {
			mVec4 tmpVec4;
			tmpVec4.theta = atan(-y/x) * 180.0 / PI;
			tmpVec4.x = x;
			tmpVec4.y = y;
			tmpVec4.z = z;
			pc_organized.push_back(tmpVec4);
		}

		if (id < lastId) {
			pc.push_back(*pcframe);
			delete(pcframe);
			pcframe = new vector<mVec3>;
		}
		mVec3 newVec;
		newVec.x = x; newVec.y = y; newVec.z = z;
		pcframe->push_back(newVec);
		lastId = id;
	}
	input.close();
	/*
	cout << "size: " << pc.size() << endl;	
	for (unsigned i=0; i<pc.size(); i++)
		if (pc[i].size()!=64)
			cout << "Found one missing scan." << endl;
	*/

	// segment the ground plane from the point cloud
	cout << "total # of points: " << pc_organized.size() << endl;
	cloud->points.resize(pc_organized.size());
	for (unsigned i=0; i<pc_organized.size(); i++) {
		cloud->points[i].x = pc_organized[i].x;
		cloud->points[i].y = pc_organized[i].y;
		cloud->points[i].z = pc_organized[i].z;
	}
	pcl::ModelCoefficients::Ptr coefficients (new pcl::ModelCoefficients);
	pcl::PointIndices::Ptr inliers (new pcl::PointIndices);
	pcl::SACSegmentation<pcl::PointXYZ> seg;
	seg.setOptimizeCoefficients (true);
	seg.setModelType (pcl::SACMODEL_PLANE);
	seg.setMethodType (pcl::SAC_RANSAC);
	seg.setDistanceThreshold (70);
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ground(new pcl::PointCloud<pcl::PointXYZ>);
	int times = 1;
	while (times--) {
		seg.setInputCloud (cloud);
		seg.segment (*inliers, *coefficients);
		std::cerr << "Ground Plane Model coefficients: " << coefficients->values[0] << " " 
        	                              << coefficients->values[1] << " "
        	                              << coefficients->values[2] << " " 
        	                              << coefficients->values[3] << std::endl;
		Vector3f n;
		n(0) = coefficients->values[0]; n(1) = coefficients->values[1]; n(2) = coefficients->values[2];
		if (n(2) < 0) n = -n;
		if (n(2) < 0.98)
			break;
		//std::cerr << "Ground Plane Points: " << inliers->indices.size () << std::endl;
		//ofstream planefile("output_plane.txt");
		//for (size_t i = 0; i < inliers->indices.size (); ++i)
		//	planefile << cloud->points[inliers->indices[i]].x << " "
    	//              << cloud->points[inliers->indices[i]].y << " "
    	//               << cloud->points[inliers->indices[i]].z << std::endl;
		//planefile.close();
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_p(new pcl::PointCloud<pcl::PointXYZ>), 
											cloud_f(new pcl::PointCloud<pcl::PointXYZ>);
		pcl::ExtractIndices<pcl::PointXYZ> extract;
    	extract.setInputCloud (cloud);
    	extract.setIndices (inliers);
    	extract.setNegative (false);
    	extract.filter (*cloud_p);
		for (size_t i = 0; i < cloud_p->points.size(); i++)
			cloud_ground->points.push_back(cloud_p->points[i]);
    	extract.setNegative (true);
    	extract.filter (*cloud_f);
    	cloud.swap (cloud_f);
	}

	pc_organized.clear();
	for (size_t i = 0; i < cloud->points.size(); i++) {
		mVec4 tmpVec4;
		tmpVec4.x = cloud->points[i].x;
		tmpVec4.y = cloud->points[i].y;
		tmpVec4.z = cloud->points[i].z;
		tmpVec4.theta = atan(-tmpVec4.y/tmpVec4.x) * 180.0 / PI;
		pc_organized.push_back(tmpVec4);
	}
	cout << "After removing ground points: " << pc_organized.size() << endl;
	sort(pc_organized.begin(), pc_organized.end(), compareAngle);

	//for (unsigned i=0; i<pc_organized.size(); i++)
	//	cout << pc_organized[i].x << " " << pc_organized[i].y << " " << pc_organized[i].z << " " << pc_organized[i].theta << endl;


	ofstream n_output("normal.txt"), p_output("points.txt");
	vector<mVec3> occluded, non_occ;
	//cout << pc_organized.size()/10*8 << endl;
	for (unsigned i=pc_organized.size()/10; i<pc_organized.size()/10*9; i++) {
		p_output << pc_organized[i].x << " " << pc_organized[i].y << " " << pc_organized[i].z << endl;
		vector<mVec4> pc_local;
		float cur_theta = pc_organized[i].theta;
		float cur_z = pc_organized[i].z;
		unsigned int left, right;
		vector<mVec4> dist;
		dist.clear();
		int flag = 0;
		float w_theta_cur = w_theta, w_z_cur = w_z;
		while (dist.size() < 10 && flag < 3) {
			//cout << dist.size() << " " << w_theta_cur << " " << w_z_cur << endl;
			pc_local.clear();
			dist.clear();
			left = i - 1;
			right = i + 1;
			while (left >= 0 && pc_organized[left].theta >= cur_theta - w_theta_cur) {
				if (pc_organized[left].z >= cur_z - w_z_cur && pc_organized[left].z <= cur_z + w_z_cur) {
					float d = sqrt((pc_organized[left].x - pc_organized[i].x)*(pc_organized[left].x - pc_organized[i].x)
							+ (pc_organized[left].y - pc_organized[i].y)*(pc_organized[left].y - pc_organized[i].y)
							+ (pc_organized[left].z - pc_organized[i].z)*(pc_organized[left].z - pc_organized[i].z));
					mVec4 tmp;
					tmp.x = pc_organized[left].x; tmp.y = pc_organized[left].y; tmp.z = pc_organized[left].z;
					tmp.theta = d;
					dist.push_back(tmp);
				}
				pc_local.push_back(pc_organized[left--]);
			}
			while (right < pc_organized.size() && pc_organized[right].theta <= cur_theta + w_theta_cur) {
				if (pc_organized[right].z >= cur_z - w_z_cur && pc_organized[right].z <= cur_z + w_z_cur) {
					float d = sqrt((pc_organized[right].x - pc_organized[i].x)*(pc_organized[right].x - pc_organized[i].x)
							+ (pc_organized[right].y - pc_organized[i].y)*(pc_organized[right].y - pc_organized[i].y)
							+ (pc_organized[right].z - pc_organized[i].z)*(pc_organized[right].z - pc_organized[i].z));
					mVec4 tmp;
					tmp.x = pc_organized[right].x; tmp.y = pc_organized[right].y; tmp.z = pc_organized[right].z;
					tmp.theta = d;
					dist.push_back(tmp);
				}
				pc_local.push_back(pc_organized[right++]);
			}

			/*
			sort(pc_local.begin(), pc_local.end(), compareZ);
			for (unsigned j=0; j<pc_local.size(); j++) {
				if (pc_local[j].z >= cur_z - w_z_cur && pc_local[j].z <= cur_z + w_z_cur) {
					float d = sqrt((pc_local[j].x - pc_organized[i].x)*(pc_local[j].x - pc_organized[i].x)
							+ (pc_local[j].y - pc_organized[i].y)*(pc_local[j].y - pc_organized[i].y)
							+ (pc_local[j].z - pc_organized[i].z)*(pc_local[j].z - pc_organized[i].z));
					mVec4 tmp;
					tmp.x = pc_local[j].x; tmp.y = pc_local[j].y; tmp.z = pc_local[j].z;
					tmp.theta = d;
					dist.push_back(tmp);
				}
			}*/

			w_theta_cur *= 2.0;
			w_z_cur *= 2.0;
			flag++;
		}

		if (dist.size() < 7) {
			n_output << 0 << " " << 0 << " " << 0 << endl;
			continue;
		}
		sort(dist.begin(),dist.end(),compareAngle);
		
		flag = 0;
		float avg_dist = 0.0;
		MatrixXf np(6,3);
		bool floor_flag = 0;
		Vector3f pnormal;
		for (unsigned j=0; j<dist.size()-6; j++) {
			for (unsigned k=0; k<6; k++) {
				np(k,0) = dist[j+k].x;
				np(k,1) = dist[j+k].y;
				np(k,2) = dist[j+k].z;
			}
			// finding the normal from the patch
			MatrixXf centered_np = np; //.rowwise() - np.colwise().mean();
			MatrixXf np_cov = centered_np.adjoint() * centered_np;
			SelfAdjointEigenSolver<MatrixXf> np_eig(np_cov);
			pnormal = np_eig.eigenvectors().col(2);
			Vector3f upz, downz;
			upz(0) = 0; downz(0) = 0;
			upz(1) = 0; downz(1) = 0;
			upz(2) = 1; downz(2) = -1;
			upz = np_eig.eigenvectors().col(2) - upz;
			downz = np_eig.eigenvectors().col(2) - downz;
			if ((upz.norm() < 0.2 || downz.norm() < 0.2))
				floor_flag = 1;
			Vector3f outpt;
			outpt(0) = dist[j+6].x; outpt(1) = dist[j+6].y; outpt(2) = dist[j+6].z;
			float distance = ( outpt.transpose() - np.colwise().mean() ) * np_eig.eigenvectors().col(2);
			if (distance < 0)
				distance = -distance;
			if (distance > 100) {
				avg_dist = dist[j+5].theta;
				flag = 1;
				break;
			}
		}

		n_output << pnormal(0) << " " << pnormal(1) << " " << pnormal(2) << endl;

		if (!flag)
			avg_dist = dist[dist.size()-1].theta;

		/* Old method to compute avg distance within the neighborhood patch
		float max_dist = 0;
		int max_ind;
		for (unsigned j=0; j<dist.size()-1; j++) {
			if (dist[j+1] - dist[j] > max_dist) {
				max_dist = dist[j+1] - dist[j];
				max_ind = j+1;
			} 
		}
		cout << dist.size() << " " << max_ind << endl;
		float avg_dist = dist[0];
		for (unsigned j=1; j<max_ind; j++) {
			//avg_dist += dist[j];
			avg_dist = 0.5 * (avg_dist + dist[j]);
		}
		//avg_dist /= max_ind;
		*/

		bool occ = false;
		float left_dist = 0.0, right_dist = 0.0;
		left = i - 1;
		right = i + 1;
		int count = 0;
		while (count < 3 && cur_theta - pc_organized[left].theta < 2.0 && left>=0)  {
			if (pc_organized[left].z - cur_z < 3 && pc_organized[left].z - cur_z > -3) {
				count++;
				float d = sqrt((pc_organized[left].x - pc_organized[i].x)*(pc_organized[left].x - pc_organized[i].x)
							+ (pc_organized[left].y - pc_organized[i].y)*(pc_organized[left].y - pc_organized[i].y)
							+ (pc_organized[left].z - pc_organized[i].z)*(pc_organized[left].z - pc_organized[i].z));
				//left_dist += d;
				left_dist = left_dist > d ? left_dist : d;
			}
			left--;
		}
		//left_dist /= count;
		if (left_dist > avg_dist + 300)
			occ = true;
		count = 0;
		while (count < 3 && pc_organized[right].theta - cur_theta < 2.0 && right < pc_organized.size())  {
			if (pc_organized[right].z - cur_z < 3 && pc_organized[left].z - cur_z > -3) {
				count++;
				float d = sqrt((pc_organized[right].x - pc_organized[i].x)*(pc_organized[right].x - pc_organized[i].x)
							+ (pc_organized[right].y - pc_organized[i].y)*(pc_organized[right].y - pc_organized[i].y)
							+ (pc_organized[right].z - pc_organized[i].z)*(pc_organized[right].z - pc_organized[i].z));
				//right_dist += d;
				right_dist = right_dist > d ? right_dist : d;
			}
			right++;
		}
		//right_dist /= count;
		if (right_dist > avg_dist + 300)
			occ = true;

		if (floor_flag)
			occ = false;
		/*
		for (unsigned j=left; j<right; j++) {
			if (pc_local[j].z < cur_z - 5 || pc_local[j].z > cur_z + 5)
				continue;
			if (pc_local[j].theta < cur_theta - 0.025 || pc_local[j].theta > cur_theta + 0.025)
				continue;
			count ++ ;
			float d = sqrt((pc_local[j].x - pc_organized[i].x)*(pc_local[j].x - pc_organized[i].x)
							+ (pc_local[j].y - pc_organized[i].y)*(pc_local[j].y - pc_organized[i].y)
							+ (pc_local[j].z - pc_organized[i].z)*(pc_local[j].z - pc_organized[i].z));
			if (d > avg_dist * 5)
				occ = true;
		}
		cout << "count: " << count << endl;
		*/

		mVec3 pt;
		pt.x = pc_organized[i].x;
		pt.y = pc_organized[i].y;
		pt.z = pc_organized[i].z;
		if (occ)
			occluded.push_back(pt);
		else
			non_occ.push_back(pt);
			
	}

	n_output.close(); p_output.close();
	cout << "occluded #: " << occluded.size() << " non-occluded #: " << non_occ.size() << endl;

	// output the classified points
	ofstream output(outputfile);
	for (unsigned i=0; i<occluded.size(); i++)
		output << occluded[i].x << " " << occluded[i].y << " " << occluded[i].z << endl;
	output.close();
	output.open(outputfile1, ios::out);
	for (unsigned i=0; i<non_occ.size(); i++)
		output << non_occ[i].x << " " << non_occ[i].y << " " << non_occ[i].z << endl;
	for (size_t i = 0; i < cloud_ground->points.size(); i++) {
		output << cloud_ground->points[i].x << " " << cloud_ground->points[i].y << " " << cloud_ground->points[i].z << endl;
	}
	output.close();

	return 0;

}
