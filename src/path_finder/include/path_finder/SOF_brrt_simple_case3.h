/*
Copyright (C) 2022 Hongkai Ye (kyle_yeh@163.com), Longji Yin (ljyin6038@163.com )
Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.
THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR IMPLIED
WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO
EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.
*/
#ifndef SOF_BRRT_SIMPLE_CASE3_H
#define SOF_BRRT_SIMPLE_CASE3_H

#include "occ_grid/occ_map.h"
#include "visualization/visualization.hpp"
#include "sampler.h"
#include "node.h"
#include "kdtree.h"
#include "custom_logger.h"
#include "multi/soft_field.h"
#include <ros/ros.h>
#include <utility>
#include <queue>
#include <algorithm>
#include <atomic>
namespace path_plan
{
  class SOF_BRRT_Simple_Case3
  {
  public:
    SOF_BRRT_Simple_Case3() {};
    SOF_BRRT_Simple_Case3(const ros::NodeHandle &nh, const env::OccMap::Ptr &mapPtr) : nh_(nh), map_ptr_(mapPtr)
    {
      nh_.param("BRRT/steer_length", steer_length_, 1.0);
      nh_.param("BRRT/search_time", search_time_, 1.0);
      nh_.param("BRRT/max_tree_node_nums", max_tree_node_nums_, 200000);

      nh_.param("BRRT_Optimize/p1", brrt_optimize_p1_, 0.8);
      nh_.param("BRRT_Optimize/p2", brrt_optimize_p2_, 0.5);
      nh_.param("BRRT_Optimize/u_p", brrt_optimize_u_p, 2.0);
      nh_.param("BRRT_Optimize/step", brrt_optimize_step_, 0.1);
      nh_.param("BRRT_Optimize/n_rays", n_rays_, 9);
      nh_.param("BRRT_Optimize/weight_grade", weight_grade_, 1);
      nh_.param("BRRT_Optimize/ray_step_size", ray_step_size_, 0.1);

      nh_.param("BRRT_Optimize/alpha", brrt_optimize_alpha_, 0.5);
      nh_.param("BRRT_Optimize/beta", brrt_optimize_beta_, 0.3);
      nh_.param("BRRT_Optimize/gamma", brrt_optimize_gamma_, 0.5);
      nh_.param("BRRT_Optimize/max_iteration", max_iteration_, 100000);
      nh_.param("BRRT_Optimize/enable2d", brrt_enable_2d, true);

      // Default R_max to 20 * steer_length
      nh_.param("BRRT_Optimize/R_max", brrt_optimize_r_max_, 20.0 * steer_length_);

      ROS_WARN_STREAM("[BRRT_Optimize_case3] param: steer_length: " << steer_length_);
      ROS_WARN_STREAM("[BRRT_Optimize_case3] param: search_time: " << search_time_);
      ROS_WARN_STREAM("[BRRT_Optimize_case3] param: max_tree_node_nums: " << max_tree_node_nums_);

      sampler_.setSamplingRange(mapPtr->getOrigin(), mapPtr->getMapSize());

      valid_tree_node_nums_ = 0;
      nodes_pool_.resize(max_tree_node_nums_);
      for (int i = 0; i < max_tree_node_nums_; ++i)
      {
        nodes_pool_[i] = new TreeNode;
      }
    }
    ~SOF_BRRT_Simple_Case3() {};

    bool plan(const Eigen::Vector3d &s, const Eigen::Vector3d &g)
    {
      reset();
      /* construct start and goal nodes */
      start_node_ = nodes_pool_[1];
      start_node_->x = s;
      start_node_->cost_from_start = 0.0;
      goal_node_ = nodes_pool_[0];
      goal_node_->x = g;
      goal_node_->cost_from_start = 0.0; // important
      valid_tree_node_nums_ = 2;         // put start and goal in tree

      // vis_ptr_->visualize_a_ball(s, 0.3, "start", visualization::Color::pink);
      // vis_ptr_->visualize_a_ball(g, 0.3, "goal", visualization::Color::steelblue);
      cache.clear(); // clear the heuristic cache before planning
      pair_pool_.clear();
      pair_pool_.setCapacity(pool_size_);
      return brrt_optimize(s, g);
    }

    vector<Eigen::Vector3d> getPath()
    {
      return final_path_;
    }

    vector<vector<Eigen::Vector3d>> getAllPaths()
    {
      return path_list_;
    }

    vector<std::pair<double, double>> getSolutions()
    {
      return solution_cost_time_pair_list_;
    }
    void set_heuristic_param(double p1, double u_p, double alpha, double beta, double gamma, double steer_length, double p2=0.5, int n_rays=9, int weight_grade=0, double ray_step_size=0.1)
    {
      brrt_optimize_p1_ = p1;
      brrt_optimize_u_p = u_p;
      brrt_optimize_alpha_ = alpha;
      brrt_optimize_beta_ = beta;
      brrt_optimize_gamma_ = gamma;
      brrt_optimize_r_max_ = 20*steer_length;
      steer_length_  = steer_length;
      brrt_optimize_p2_ = p2;
      n_rays_ = n_rays;
      weight_grade_ = weight_grade;
      ray_step_size_ = std::max(0.01, ray_step_size);
    }
    // Experiment switches for checking the reproduction against the paper. The defaults
    // keep the original behaviour. r_max <= 0 keeps R_max = 20 * steer_length.
    // pool_size > 0 replaces the unbounded heap cache by a fixed-size pool of best pairs.
    // pop_guide = false keeps the guide pair in the cache/pool instead of removing it.
    void set_variant(double r_max, bool exploration, int knn_k, bool knn_exact, int pool_size, bool pop_guide)
    {
      if (r_max > 0)
        brrt_optimize_r_max_ = r_max;
      use_exploration_ = exploration;
      knn_k_ = std::max(1, knn_k);
      knn_exact_ = knn_exact;
      pool_size_ = pool_size;
      pop_guide_ = pop_guide;
    }
    // reject_invalid_sample = false: like RRT-Connect and Algorithm 1, a sample inside an
    // obstacle is still steered towards instead of ending the iteration.
    // apf_always = true: APF steering is applied even when the sample is within one step.
    // explore_trigger / explore_len: exploration mode thresholds (original 20 / 50).
    void set_sampling_variant(bool reject_invalid_sample, bool apf_always, int explore_trigger, int explore_len)
    {
      reject_invalid_sample_ = reject_invalid_sample;
      apf_always_ = apf_always;
      explore_trigger_ = std::max(1, explore_trigger);
      explore_len_ = std::max(0, explore_len);
    }
    // seed >= 0: repeatable run. The default keeps std::random_device.
    void set_seed(long seed)
    {
      seed_ = seed;
      plan_count_ = 0;
      if (seed >= 0)
        sampler_.setSeed(seed);
    }
    // seconds > 0: stop searching after this long. The default 0 means no time limit.
    void set_time_limit(double seconds)
    {
      time_limit_ = seconds;
    }
    // I1 (multi-robot "aware" mode): the paths of the robots planned before this one. With a field,
    // a metre of a LEA ray near those paths counts only 1 / (1 + cost * w) metres, so the sector
    // weights and the sampling radius both shrink there, and heuristicSteer pushes the new point
    // away from them by push * steer_length * w. nullptr, or cost = push = 0: the original planner.
    // The field must outlive the plan() calls that use it.
    void set_soft_field(const multi::SoftField *field) { soft_ = field; }
    void set_soft_param(double cost, double push, bool push_safe = true)
    {
      soft_cost_ = std::max(0.0, cost);
      soft_push_ = std::max(0.0, push);
      soft_push_safe_ = push_safe;
    }
    void setVisualizer(const std::shared_ptr<visualization::Visualization> &visPtr)
    {
      vis_ptr_ = visPtr;
    };
    void set_max_iteration(int iter)
    {
      max_iteration_ = iter;
    }
    int get_number_of_iteration()
    {
      return number_of_iterations_;
    }
    int get_valid_tree_node_nums()
    {
      return valid_tree_node_nums_;
    }
    double get_final_path_use_time_()
    {
      return final_path_use_time_;
    }
  private:
    // nodehandle params
    ros::NodeHandle nh_;
    env::OccMap::Ptr map_ptr_;

    BiasSampler sampler_;
    double brrt_optimize_p1_;
    double brrt_optimize_p2_;
    double brrt_optimize_p_goal_;
    double brrt_optimize_u_p;
    double brrt_optimize_step_;
    double brrt_optimize_alpha_;
    double brrt_optimize_beta_;
    double brrt_optimize_gamma_;
    double ray_step_size_;
    int n_rays_;
    int weight_grade_;
    int max_iteration_;
    double steer_length_;
    double search_time_;
    double brrt_optimize_r_max_;
    int max_tree_node_nums_;
    int number_of_iterations_;
    int valid_tree_node_nums_;
    double first_path_use_time_;
    double final_path_use_time_;
    bool brrt_enable_2d;

    double cost_best_;
    std::vector<TreeNode *> nodes_pool_;
    TreeNode *start_node_;
    TreeNode *goal_node_;
    vector<Eigen::Vector3d> final_path_;
    vector<vector<Eigen::Vector3d>> path_list_;
    vector<std::pair<double, double>> solution_cost_time_pair_list_;
    std::vector<Eigen::Vector3d> x_rand_list_;

    std::shared_ptr<visualization::Visualization> vis_ptr_;
    HeuristicCache cache;
    BoundedPairPool pair_pool_;
    bool use_exploration_ = true;
    int knn_k_ = 30;
    bool knn_exact_ = false;
    int pool_size_ = 0;
    bool pop_guide_ = true;
    bool reject_invalid_sample_ = true;
    bool apf_always_ = false;
    int explore_trigger_ = 20;
    int explore_len_ = 50;
    long seed_ = -1;
    long plan_count_ = 0;
    double time_limit_ = 0.0;
    const multi::SoftField *soft_ = nullptr;
    double soft_cost_ = 0.0;
    double soft_push_ = 0.0;
    bool soft_push_safe_ = true;
    bool step_mode_ = false;
    int  step_interval_ = 1;
    std::atomic<bool> next_step_{false};
  public:
    void setStepMode(bool mode) { step_mode_ = mode; }
    void setStepInterval(int interval) { step_interval_ = std::max(1, interval); }
    void triggerNextStep() { next_step_ = true; }

    void visualizeRays(const Eigen::Vector3d &x_temp, const std::vector<double> &ray_lengths, int sector = -1)
    {
      if (!vis_ptr_) return;
      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> rays;
      for (int i = 0; i < n_rays_; ++i)
      {
        double angle = i * (2.0 * M_PI / n_rays_);
        Eigen::Vector3d dir(std::cos(angle), std::sin(angle), 0.0);
        rays.emplace_back(x_temp, x_temp + dir * ray_lengths[i]);
      }
      vis_ptr_->visualize_pairline(rays, "sof_brrt_case3/sampling_rays", visualization::Color::yellow, 0.02);

      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> boundaries;
      double sector_size = 2.0 * M_PI / n_rays_;
      double boundary_len = 1.0; // Fixed length for boundaries
      for (int i = 0; i < n_rays_; ++i)
      {
        double angle = (i + 0.5) * sector_size;
        Eigen::Vector3d dir(std::cos(angle), std::sin(angle), 0.0);
        boundaries.emplace_back(x_temp, x_temp + dir * boundary_len);
      }
      vis_ptr_->visualize_pairline(boundaries, "sof_brrt_case3/sector_boundaries", visualization::Color::black, 0.04);

      if (sector >= 0) {
        double angle = sector * sector_size;
        Eigen::Vector3d dir(std::cos(angle), std::sin(angle), 0.0);
        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> selected_ray;
        selected_ray.emplace_back(x_temp, x_temp + dir * ray_lengths[sector]);
        vis_ptr_->visualize_pairline(selected_ray, "sof_brrt_case3/selected_sector", visualization::Color::red, 0.08);
      }
    }

    void visualizeWholeTree()
    {
      if (!vis_ptr_) return;
      // Sample and visualize the resultant tree
      vector<Eigen::Vector3d> vertice;
      vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> edges;
      vertice.clear();
      edges.clear();
      sampleWholeTree(start_node_, vertice, edges);
      sampleWholeTree(goal_node_, vertice, edges);
      std::vector<visualization::BALL> tree_nodes;
      tree_nodes.reserve(vertice.size());
      visualization::BALL node_p;
      node_p.radius = 0.3;
      for (size_t i = 0; i < vertice.size(); ++i)
      {
        node_p.center = vertice[i];
        tree_nodes.push_back(node_p);
      }
      vis_ptr_->visualize_balls(tree_nodes, "sof_brrt_case3/tree_vertice", visualization::Color::blue, 0.5);
      vis_ptr_->visualize_pairline(edges, "sof_brrt_case3/tree_edges", visualization::Color::blue, 0.6);

      std::vector<visualization::BALL> rand_nodes;
      rand_nodes.reserve(x_rand_list_.size());
      visualization::BALL rand_node_p;
      rand_node_p.radius = 0.5;
      for (size_t i = 0; i < x_rand_list_.size(); ++i)
      {
        rand_node_p.center = x_rand_list_[i];
        rand_nodes.push_back(rand_node_p);
      }
      vis_ptr_->visualize_balls(rand_nodes, "sof_brrt_case3/rand_nodes", visualization::Color::green, 1);
    }

  private:

    void reset()
    {
      final_path_.clear();
      path_list_.clear();
      cost_best_ = DBL_MAX;

      solution_cost_time_pair_list_.clear();
      for (int i = 0; i < valid_tree_node_nums_; i++)
      {
        nodes_pool_[i]->parent = nullptr;
        nodes_pool_[i]->children.clear();
      }
      valid_tree_node_nums_ = 0;
      x_rand_list_.clear();
    }

    double calDist(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2)
    {
      return (p1 - p2).norm();
    }

    RRTNode3DPtr addTreeNode(RRTNode3DPtr &parent, const Eigen::Vector3d &state,
                             const double &cost_from_start, const double &cost_from_parent)
    {
      RRTNode3DPtr new_node_ptr = nodes_pool_[valid_tree_node_nums_];
      valid_tree_node_nums_++;
      new_node_ptr->parent = parent;
      parent->children.push_back(new_node_ptr);
      new_node_ptr->x = state;
      new_node_ptr->cost_from_start = cost_from_start;
      new_node_ptr->cost_from_parent = cost_from_parent;
      return new_node_ptr;
    }

    void changeNodeParent(RRTNode3DPtr &node, RRTNode3DPtr &parent, const double &cost_from_parent)
    {
      if (node->parent)
        node->parent->children.remove(node); // DON'T FORGET THIS, remove it form its parent's children list
      node->parent = parent;
      node->cost_from_parent = cost_from_parent;
      node->cost_from_start = parent->cost_from_start + cost_from_parent;
      parent->children.push_back(node);

      // for all its descedants, change the cost_from_start and tau_from_start;
      RRTNode3DPtr descendant(node);
      std::queue<RRTNode3DPtr> Q;
      Q.push(descendant);
      while (!Q.empty())
      {
        descendant = Q.front();
        Q.pop();
        for (const auto &leafptr : descendant->children)
        {
          leafptr->cost_from_start = leafptr->cost_from_parent + descendant->cost_from_start;
          Q.push(leafptr);
        }
      }
    }

    void fillPath(const RRTNode3DPtr &node_A, const RRTNode3DPtr &node_B, vector<Eigen::Vector3d> &path)
    {
      path.clear();
      RRTNode3DPtr node_ptr = node_A;
      while (node_ptr->parent)
      {
        path.push_back(node_ptr->x);
        node_ptr = node_ptr->parent;
      }
      path.push_back(start_node_->x);
      std::reverse(std::begin(path), std::end(path));

      node_ptr = node_B;
      while (node_ptr->parent)
      {
        path.push_back(node_ptr->x);
        node_ptr = node_ptr->parent;
      }
      path.push_back(goal_node_->x);
    }

    Eigen::Vector3d vanillaSteer(const Eigen::Vector3d &nearest_node_p, const Eigen::Vector3d &rand_node_p, double len)
    {
      Eigen::Vector3d diff_vec = rand_node_p - nearest_node_p;
      double dist = diff_vec.norm();
      if (dist <= len)
        return rand_node_p;
      else
        return nearest_node_p + diff_vec * len / dist;
    }

    Eigen::Vector3d heuristicSteer(const Eigen::Vector3d &nearest_node_p, const Eigen::Vector3d &rand_node_p, double len, const Eigen::Vector3d& target_pos)
    {
      Eigen::Vector3d diff_vec = rand_node_p - nearest_node_p;
      double dist = diff_vec.norm();
      if (dist < 1e-9 || (dist <= len && !apf_always_))
      {
        return rand_node_p;
      }

      Eigen::Vector3d v_rand = diff_vec / dist;

      Eigen::Vector3d diff_target = target_pos - nearest_node_p;
      double targetDist = diff_target.norm();
      Eigen::Vector3d v_target = (targetDist > 1e-6) ? (diff_target / targetDist) : diff_target;

      double maxDist = map_ptr_->getMapSize().norm();
      double phi = len * (1.0 / (1.0 + std::exp(-(targetDist / maxDist) * 5.0)));

      Eigen::Vector3d q_new_temp = nearest_node_p + len * v_rand + phi * v_target;

      if (!map_ptr_->isStateValid(q_new_temp))
      {
        Eigen::Vector3d diff_obs = (q_new_temp - nearest_node_p);
        double obsDist = diff_obs.norm();
        Eigen::Vector3d v_obs = (obsDist > 1e-6) ? (diff_obs / obsDist) : diff_obs;

        double eta = len * (1.0 / (1.0 + std::exp(-(obsDist / (2.0 * len)) * 5.0)));

        Eigen::Vector3d t1(-v_obs.y(), v_obs.x(), 0.0);
        Eigen::Vector3d t2(v_obs.y(), -v_obs.x(), 0.0);

        Eigen::Vector3d T_v;
        if (t1.dot(v_target) < t2.dot(v_target))
        {
          T_v = t2;
        }
        else
        {
          T_v = t1;
        }
        if (T_v.norm() > 1e-6)
          T_v.normalize();
        else
          T_v = Eigen::Vector3d(0, 0, 0);

        return softPush(nearest_node_p, q_new_temp + eta * T_v, len);
      }
      else
      {
        return softPush(nearest_node_p, q_new_temp, len);
      }
    }

    bool softActive() const { return soft_ && !soft_->empty(); }

    // push_safe: a push that lands in an obstacle, or whose edge from `from` is blocked, is dropped and
    // the unpushed point kept, so that the push does not waste the iteration.
    Eigen::Vector3d softPush(const Eigen::Vector3d &from, const Eigen::Vector3d &q, double len) const
    {
      if (soft_push_ <= 0.0 || !softActive())
        return q;
      const double w = soft_->weight(q.x(), q.y());
      if (w <= 0.0)
        return q;
      const Eigen::Vector2d v = soft_->away(q.x(), q.y());
      const Eigen::Vector3d pushed = q + Eigen::Vector3d(v.x(), v.y(), 0.0) * (soft_push_ * len * w);
      if (soft_push_safe_ && (!map_ptr_->isStateValid(pushed) || !map_ptr_->isSegmentValid(from, pushed)))
        return q;
      return pushed;
    }

    bool greedySteer(const Eigen::Vector3d &x_near, const Eigen::Vector3d &x_target, vector<Eigen::Vector3d> &x_connects, const double len)
    {
      double vec_length = (x_target - x_near).norm();
      Eigen::Vector3d vec_unit = (x_target - x_near) / vec_length;
      x_connects.clear();

      if (vec_length < len)
        return map_ptr_->isSegmentValid(x_near, x_target);

      Eigen::Vector3d x_new, x_pre = x_near;
      double steered_dist = 0;

      while (steered_dist + len < vec_length)
      {
        x_new = x_pre + len * vec_unit;
        if ((!map_ptr_->isStateValid(x_new)) || (!map_ptr_->isSegmentValid(x_new, x_pre)))
          return false;

        x_pre = x_new;
        x_connects.push_back(x_new);
        steered_dist += len;
      }
      return map_ptr_->isSegmentValid(x_target, x_pre);
    }
    double computeH(const Eigen::Vector3d &si, const Eigen::Vector3d &gi, bool si_is_start_tree = true)
    {
      Eigen::Vector3d si_gi, si_G, gi_S;
      double si_gi_dist, si_G_dist, gi_S_dist, h;
      si_gi = si - gi;
      if (si_is_start_tree) {
        si_G = si - goal_node_->x;
        gi_S = gi - start_node_->x;
      } else {
        si_G = si - start_node_->x;
        gi_S = gi - goal_node_->x;
      }
      si_gi_dist = si_gi.norm();
      si_G_dist = si_G.norm();
      gi_S_dist = gi_S.norm();
      h = brrt_optimize_alpha_ * si_gi_dist + brrt_optimize_beta_ * si_G_dist + brrt_optimize_gamma_ * gi_S_dist;
      return h;
    }


    void update_cache_nearest_heuristic(RRTNode3DPtr nodeSi,kdtree *treeA, kdtree *treeB, bool is_treeA_start)
    {

      // Iterate through all nodes in treeA

      // Find the nearest node in treeB to the current node in treeA
      // struct kdres *nodesB = kd_nearest_range3(treeB, nodeSi->x[0], nodeSi->x[1], nodeSi->x[2], DBL_MAX);
      struct kdres *nodesB = knn_exact_ ? kd_nearest_n_exact(treeB, nodeSi->x.data(), knn_k_)
                                        : kd_nearest_n(treeB, nodeSi->x.data(), knn_k_);
      while (!kd_res_end(nodesB))
      {
        RRTNode3DPtr nodeGi = (RRTNode3DPtr)kd_res_item_data(nodesB);
        double h = is_treeA_start ? computeH(nodeSi->x, nodeGi->x, true) : computeH(nodeSi->x, nodeGi->x, false);
        insertPair(nodeSi, treeA, nodeGi, treeB, h);  // same as insert(nodeB, treeB_ptr, nodeA, treeA_ptr, 1.23)
        kd_res_next(nodesB);
      }
      kd_res_free(nodesB);
    }

    void insertPair(RRTNode3DPtr a, kdtree *treeA, RRTNode3DPtr b, kdtree *treeB, double h)
    {
      if (pool_size_ > 0)
        pair_pool_.insert(a, treeA, b, treeB, h);
      else
        cache.insert(a, treeA, b, treeB, h);
    }

    bool selectGuidePair(kdtree *treeA, kdtree *treeB, RRTNode3DPtr &si, RRTNode3DPtr &gi, double &h)
    {
      if (pool_size_ > 0)
        return pair_pool_.minByTree(treeA, treeB, si, gi, h, pop_guide_);
      if (pop_guide_)
        return cache.popMinByTree(treeA, treeB, si, gi, h);
      return cache.getMinByTree(treeA, treeB, si, gi, h);
    }
    Eigen::Vector3d get_sample_valid()
    {
      Eigen::Vector3d x_rand;
      sampler_.samplingOnce(x_rand);
      // samplingOnce(x_rand);
      while (!map_ptr_->isStateValid(x_rand))
      {
        sampler_.samplingOnce(x_rand);
      }
      return x_rand;
    }

    std::vector<double> shootRays(const Eigen::Vector3d &x_temp, int n_rays = 9, double max_dist = 5.0, double ray_step_size = 0.1)
    {
      std::vector<double> ray_lengths(n_rays, 0.0);
      if (ray_step_size <= 1e-6) {
          ROS_ERROR_STREAM("[SOF_BRRT] ray_step_size is too small: " << ray_step_size << ". Using 0.1 instead.");
          ray_step_size = 0.1;
      }

      const bool soft = soft_cost_ > 0.0 && softActive();
      for (int i = 0; i < n_rays; ++i)
      {
        double angle = i * (2.0 * M_PI / n_rays);
        Eigen::Vector3d dir(std::cos(angle), std::sin(angle), 0.0);
        double len = 0.0;
        double soft_len = 0.0; // I1: the length the ray is worth
        Eigen::Vector3d p = x_temp;

        while (len < max_dist)
        {
          p += dir * ray_step_size;
          if (!map_ptr_->isStateValid(p))
          {
            break;
          }
          len += ray_step_size;
          if (soft)
            soft_len += ray_step_size / (1.0 + soft_cost_ * soft_->weight(p.x(), p.y()));
        }
        ray_lengths[i] = soft ? soft_len : len;
      }
      return ray_lengths;
    }

    bool intersectRaySphere(const Eigen::Vector3d &A, const Eigen::Vector3d &D, const Eigen::Vector3d &B, double radius, Eigen::Vector3d &intersection, float escape = 0.002)
    {
      Eigen::Vector3d m = A - B;
      double a = D.dot(D), b = 2.0 * D.dot(m), c = m.dot(m) - radius * radius;
      double discriminant = b * b - 4 * a * c;
      if (discriminant < 0)
        return false;

      double sqrt_disc = std::sqrt(discriminant), t1 = (-b - sqrt_disc) / (2 * a), t2 = (-b + sqrt_disc) / (2 * a);
      double t = (std::abs(t1) > escape) ? t1 : ((std::abs(t2) > escape) ? t2 : std::numeric_limits<double>::max());
      if (t == std::numeric_limits<double>::max())
        return false;
      intersection = A + t * D;
      return true;
    }


    Eigen::Vector3d computeT(const Eigen::Vector3d &A, const Eigen::Vector3d &B, const Eigen::Vector3d &X)
    {
      Eigen::Vector3d AX = X - A;
      Eigen::Vector3d AB = B - A;
      Eigen::Vector3d D = AX + AB;
      double radius = AB.norm();
#ifdef DEBUG
      if (vis_ptr_)
      {
        vis_ptr_->visualize_a_ball(B, radius, "/brrt_optimize/guide", visualization::Color::yellow, 0.3);
      }
#endif
      Eigen::Vector3d intersection;
      if (intersectRaySphere(A, D, B, radius, intersection))
      {
        return intersection;
      }
      else
      {
        return A + D;
      }
    }
#ifdef DEBUG
    void print_vector3d(std::string name, Eigen::Vector3d &p)
    {
      std::cout << name << " x: " << p[0] << " y: " << p[1] << " z: " << p[2] << std::endl;
    }
#endif
    double computePbias(
        double Pinit,
        double h_start_goal,
        const Eigen::Vector3d &sguide,
        const Eigen::Vector3d &tguide,
        bool is_sguide_start)
    {

      if (h_start_goal == 0.0  ||  brrt_optimize_u_p <= 0.00001)
      {
        // Avoid division by zero
        return Pinit;
      }
      double h_sguide_tguide = computeH(sguide, tguide, is_sguide_start);
      double ratio = brrt_optimize_u_p * (h_start_goal - h_sguide_tguide) / h_start_goal;
      double Pbias = Pinit * (1-std::exp(-ratio));
      return Pbias;
    }
    bool brrt_optimize(const Eigen::Vector3d &s, const Eigen::Vector3d &g)
    {
      ROS_INFO_STREAM("Start SOF Case 3");
      ros::SteadyTime rrt_start_time = ros::SteadyTime::now(); // monotonic: wall-clock steps must not count as search time
      bool tree_connected = false;
      bool path_reverse = false;

      double h_start_goal = computeH(start_node_->x, goal_node_->x);

      int no_improvement_count = 0;
      int exploration_mode_count = 0;
      double best_h = DBL_MAX;
      const double epsilon = 1e-4;

      // insert start and goal node to cache
      /* kd tree init */
      kdtree *kdtree_1 = kd_create(3);
      kdtree *kdtree_2 = kd_create(3);
      // Add start and goal nodes to kd trees
      kd_insert3(kdtree_1, start_node_->x[0], start_node_->x[1], start_node_->x[2], start_node_);
      kd_insert3(kdtree_2, goal_node_->x[0], goal_node_->x[1], goal_node_->x[2], goal_node_);
      RRTNode3DPtr selected_SI = start_node_, selected_GI = goal_node_;
      // double min_houristic = h_start_goal;
      kdtree *treeA = kdtree_1;
      kdtree *treeB = kdtree_2;

      std::random_device rd;                                // Seed
      std::mt19937 gen(seed_ >= 0 ? (unsigned)(seed_ + (++plan_count_)) : rd()); // Mersenne Twister engine
      std::uniform_real_distribution<double> dis(0.0, 1.0); // Uniform distribution [0,1)

      /* main loop */
      number_of_iterations_ = 0;


      insertPair(start_node_, treeA, goal_node_, treeB, h_start_goal); // insert start and goal node to cache

      for (number_of_iterations_ = 0; number_of_iterations_ < max_iteration_; ++number_of_iterations_)
      {
        if (time_limit_ > 0 && (number_of_iterations_ & 63) == 0 && (ros::SteadyTime::now() - rrt_start_time).toSec() > time_limit_)
          break;

        bool in_exploration = (exploration_mode_count > 0);
        if (in_exploration) {
          exploration_mode_count--;
        }

        double random01 = dis(gen);
        struct kdres *p_nearestA = nullptr, *p_nearestB = nullptr;
        RRTNode3DPtr nearest_nodeA, nearest_nodeB;
        double h_tmp;
        double pbias = 0.0;

        Eigen::Vector3d x_rand;
        Eigen::Vector3d x_temp;
        Eigen::Vector3d x_new;

        if (in_exploration) {
          // 1. Random Exploration Mode: uniform sampling + heuristicSteer(phi=0)
          sampler_.samplingOnce(x_rand);
          if (reject_invalid_sample_ && !map_ptr_->isStateValid(x_rand)) {
            std::swap(treeA, treeB);
            path_reverse = !path_reverse;
            continue;
          }
          x_rand_list_.push_back(x_rand);
          p_nearestA = kd_nearest3(treeA, x_rand[0], x_rand[1], x_rand[2]);
          if (p_nearestA == nullptr) {
            std::swap(treeA, treeB);
            path_reverse = !path_reverse;
            continue;
          }
          nearest_nodeA = (RRTNode3DPtr)kd_res_item_data(p_nearestA);
          kd_res_free(p_nearestA);

          x_new = heuristicSteer(nearest_nodeA->x, x_rand, steer_length_, nearest_nodeA->x);
          if ((!map_ptr_->isStateValid(x_new)) || (!map_ptr_->isSegmentValid(nearest_nodeA->x, x_new))) {
            std::swap(treeA, treeB);
            path_reverse = !path_reverse;
            continue;
          }
          p_nearestB = kd_nearest3(treeB, x_new[0], x_new[1], x_new[2]);
          if (p_nearestB == nullptr) {
            std::swap(treeA, treeB);
            path_reverse = !path_reverse;
            continue;
          }
          nearest_nodeB = (RRTNode3DPtr)kd_res_item_data(p_nearestB);
          kd_res_free(p_nearestB);
        } else {
          // Heuristic mode block
          if (selectGuidePair(treeA, treeB, selected_SI, selected_GI, h_tmp)) {
            if (h_tmp < best_h - epsilon) {
              best_h = h_tmp;
              no_improvement_count = 0;
            } else {
              no_improvement_count++;
            }
            pbias = computePbias(brrt_optimize_p1_, h_start_goal, selected_SI->x, selected_GI->x, !path_reverse);
          } else {
            no_improvement_count++;
          }

          if (use_exploration_ && no_improvement_count >= explore_trigger_) {
            exploration_mode_count = explore_len_;
            no_improvement_count = 0;
            std::swap(treeA, treeB);
            path_reverse = !path_reverse;
            continue;
          }

          if (random01 < pbias) {
            // 2. Heuristic expansion mode: ray sampling + heuristicSteer
            x_temp = selected_SI->x;
            Eigen::Vector3d v_SiGi = selected_GI->x - selected_SI->x;
            v_SiGi.z() = 0.0;
            double SiGi_dist = v_SiGi.norm();
            if (SiGi_dist > 1e-6) v_SiGi /= SiGi_dist;

            std::vector<double> ray_lengths = shootRays(x_temp, n_rays_, brrt_optimize_r_max_, ray_step_size_);
            std::vector<double> ray_weights(n_rays_);
            double total_w = 0.0;
            for (int i = 0; i < n_rays_; ++i) {
                double angle = i * (2.0 * M_PI / n_rays_);
                Eigen::Vector3d sector_dir(std::cos(angle), std::sin(angle), 0.0);
                double dot_val = v_SiGi.dot(sector_dir);
                double angle_diff = std::acos(std::max(-1.0, std::min(1.0, dot_val)));
                ray_weights[i] = std::pow(ray_lengths[i], weight_grade_) * std::cos(angle_diff / 2.0);
                total_w += ray_weights[i];
            }

            if (total_w < 1e-9) {
                std::swap(treeA, treeB);
                path_reverse = !path_reverse;
                continue;
            }

            double rand_w = dis(gen) * total_w;
            int sector = 0;
            double accum = 0.0;
            for (int i = 0; i < n_rays_; ++i) {
                accum += ray_weights[i];
                if (rand_w <= accum) {
                    sector = i;
                    break;
                }
            }

            double sector_size = 2.0 * M_PI / n_rays_;
            double center_angle = sector * sector_size;
            double min_angle = center_angle - (sector_size / 2.0);
            double max_angle = center_angle + (sector_size / 2.0);
            double R_max = ray_lengths[sector];

            double r = std::sqrt(dis(gen)) * R_max;
            double theta = min_angle + dis(gen) * (max_angle - min_angle);

            x_rand[0] = x_temp[0] + r * std::cos(theta);
            x_rand[1] = x_temp[1] + r * std::sin(theta);
            x_rand[2] = x_temp[2];

            if (reject_invalid_sample_ && !map_ptr_->isStateValid(x_rand)) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }
            x_rand_list_.push_back(x_rand);

            if (step_mode_) {
              visualizeRays(x_temp, ray_lengths, sector);
              vis_ptr_->visualize_a_ball(x_rand, 0.3, "sof_brrt_case3/x_rand", visualization::Color::yellow);
            }

            nearest_nodeA = selected_SI;
            x_new = heuristicSteer(nearest_nodeA->x, x_rand, steer_length_, selected_GI->x);
            if ((!map_ptr_->isStateValid(x_new)) || (!map_ptr_->isSegmentValid(nearest_nodeA->x, x_new))) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }
            nearest_nodeB = selected_GI;
          } else {
            // 3. Uniform expansion mode: random sampling + vanillaSteer
            sampler_.samplingOnce(x_rand);
            if (reject_invalid_sample_ && !map_ptr_->isStateValid(x_rand)) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }
            x_rand_list_.push_back(x_rand);
            p_nearestA = kd_nearest3(treeA, x_rand[0], x_rand[1], x_rand[2]);
            if (p_nearestA == nullptr) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }
            nearest_nodeA = (RRTNode3DPtr)kd_res_item_data(p_nearestA);
            kd_res_free(p_nearestA);

            x_new = vanillaSteer(nearest_nodeA->x, x_rand, steer_length_);
            if ((!map_ptr_->isStateValid(x_new)) || (!map_ptr_->isSegmentValid(nearest_nodeA->x, x_new))) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }

            p_nearestB = kd_nearest3(treeB, x_new[0], x_new[1], x_new[2]);
            if (p_nearestB == nullptr) {
              std::swap(treeA, treeB);
              path_reverse = !path_reverse;
              continue;
            }
            nearest_nodeB = (RRTNode3DPtr)kd_res_item_data(p_nearestB);
            kd_res_free(p_nearestB);
          }
        }

        // Extend Node A by steer
        double dist_from_A = nearest_nodeA->cost_from_start + steer_length_;
        RRTNode3DPtr new_nodeA(nullptr);
        if (valid_tree_node_nums_ + 1 >= max_tree_node_nums_)
        {
           valid_tree_node_nums_ = max_tree_node_nums_; // max_node_num reached
          break;
        }
        new_nodeA = addTreeNode(nearest_nodeA, x_new, dist_from_A, steer_length_);

        if (step_mode_)
        {
          vis_ptr_->visualize_a_ball(nearest_nodeA->x, 0.35, "sof_brrt/parent_node", visualization::Color::green);
          vis_ptr_->visualize_a_ball(new_nodeA->x, 0.35, "sof_brrt/new_node", visualization::Color::pink);
        }

        kd_insert3(treeA, x_new[0], x_new[1], x_new[2], new_nodeA);
        update_cache_nearest_heuristic(new_nodeA, treeA, treeB, !path_reverse); // update cache with new node

        /* request x_new's nearest node in treeB */
        /* Greedy steer & check connection */
        vector<Eigen::Vector3d> x_connects;
        bool isConnected = greedySteer(nearest_nodeB->x, x_new, x_connects, steer_length_);

        /* Add the steered nodes to treeB */
        RRTNode3DPtr new_nodeB = nearest_nodeB;
        if (!x_connects.empty()) {
          if (valid_tree_node_nums_ + (int)x_connects.size() >= max_tree_node_nums_) {
            valid_tree_node_nums_ = max_tree_node_nums_; // max_node_num reached
            break;
          }

          for (auto x_connect : x_connects) {
            new_nodeB = addTreeNode(new_nodeB, x_connect, new_nodeB->cost_from_start + steer_length_, steer_length_);
            kd_insert3(treeB, x_connect[0], x_connect[1], x_connect[2], new_nodeB);
          }
          update_cache_nearest_heuristic(new_nodeB, treeB, treeA, path_reverse);
        }

        /* If connected, trace the connected path */
        if (isConnected) {
          tree_connected = true;
          double path_cost = new_nodeA->cost_from_start + new_nodeB->cost_from_start + calDist(new_nodeB->x, new_nodeA->x);
          if (path_cost < cost_best_) {
            vector<Eigen::Vector3d> curr_best_path;
            if (path_reverse)
              fillPath(new_nodeB, new_nodeA, curr_best_path);
            else
              fillPath(new_nodeA, new_nodeB, curr_best_path);
            path_list_.emplace_back(curr_best_path);
            solution_cost_time_pair_list_.emplace_back(path_cost, (ros::SteadyTime::now() - rrt_start_time).toSec());
            cost_best_ = path_cost;
          }
          break;
        } else {
          std::swap(treeA, treeB);
          path_reverse = !path_reverse;
        }

        if (step_mode_ && (number_of_iterations_ % step_interval_ == 0)) {
          visualizeWholeTree();
          next_step_ = false;
          while (step_mode_ && !next_step_ && ros::ok()) {
            ros::Duration(0.01).sleep();
          }
        }
      } // End of for loop
      final_path_use_time_ = (ros::SteadyTime::now() - rrt_start_time).toSec();
#ifdef DEBUG
      visualizeWholeTree();
#endif
      if (tree_connected)
      {
        final_path_ = path_list_.back();
      }
#ifdef DEBUG
      else if (valid_tree_node_nums_ == max_tree_node_nums_)
      {
        ROS_ERROR_STREAM("[SOF_BRRT_Optimize_case3]: NOT CONNECTED TO GOAL after " << max_tree_node_nums_ << " nodes added to rrt-tree");
      }
      else
      {
        ROS_ERROR_STREAM("[SOF_BRRT_Optimize_case3]: NOT CONNECTED TO GOAL after " << (ros::SteadyTime::now() - rrt_start_time).toSec() << " seconds");
      }
#endif
      kd_free(kdtree_1);
      kd_free(kdtree_2);
      return tree_connected;
    }

    void sampleWholeTree(const RRTNode3DPtr &root, vector<Eigen::Vector3d> &vertice, vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> &edges)
    {
      if (root == nullptr)
        return;

      // whatever dfs or bfs
      RRTNode3DPtr node = root;
      std::queue<RRTNode3DPtr> Q;
      Q.push(node);
      while (!Q.empty())
      {
        node = Q.front();
        Q.pop();
        for (const auto &leafptr : node->children)
        {
          vertice.push_back(leafptr->x);
          edges.emplace_back(std::make_pair(node->x, leafptr->x));
          Q.push(leafptr);
        }
      }
    }

  public:
    void samplingOnce(Eigen::Vector3d &sample)
    {
      static int i = 0;
      sample = preserved_samples_[i];
      i++;
      i = i % preserved_samples_.size();
    }

    void setPreserveSamples(const vector<Eigen::Vector3d> &samples)
    {
      preserved_samples_ = samples;
    }
    vector<Eigen::Vector3d> preserved_samples_;
  };

} // namespace path_plan
#endif